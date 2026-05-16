
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <Wire.h>
#include "driver/adc.h"
#include "esp_adc_cal.h"
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <WebServer.h>
#include <HTTPClient.h> 

const char* ipv4_address = "192.168.1.1";
const char* ssid = "pump_controller";
const char* password = "pump_controller";
const char* firmware_version = "v1.0.8"; // used for me to prove the firmware actually updated or not, increment occasionally
const char* board_name = "Pump Controller Rev A";
const char* ota_name = "PCRA"; // no spaces, keep this simple 
WebServer server(80);

static const int io_j3_p2_uart_fc2mcu_io13 = 13;
static const int io_j3_p3_uart_mcu2fc_io14 = 14;

static const int buck_pg_io = 2;
static const int vin_threshold_io = 4;
static const int lm66200_status_io = 8;
static const int i2c_sns_interrupt_io = 34;

static const int vsns_vin_io = 5;
static const float vin_sns_top_resistor_value = 51000;
static const float vin_sns_bottom_resistor_value = 3300.0;
static const float vin_sns_sum_resistor_value = 54300.0;

static const int vsns_bridge_io = 6;
static const float bridge_vsns_top_resistor_value = 51000;
static const float bridge_vsns_bottom_resistor_value = 3300.0;
static const float bridge_vsns_sum_resistor_value = 54300.0;

static const int vsns_gdrive_io = 7;
static const float gdrive_vsns_top_resistor_value = 30000;
static const float gdrive_vsns_bottom_resistor_value = 5600.0;
static const float gdrive_vsns_sum_resistor_value = 35600.0;

static const float drv87700_inha_io =  9;
static const float drv87700_inla_io = 10;
static const float drv87700_inhb_io = 11;
static const float drv87700_inlb_io = 12;

static const float buck_en_io = 17;
static const float buck_adjust_pwm_io = 18;

static const float kilo = 1000.0f;
static const float buck_rfb1 =330.0f*kilo; // from VOUT to FB
static const float buck_rfb2 =12.0f*kilo; // from FB to GND
static const float buck_rfb3 =39.0f*kilo; //  from VINJ to FB
static const float buck_vref = 0.8f;

static const float led_io = 16; // LED_A
static const float neopixel_io = 15; // NPIXEL_DATA
static const uint8_t neopixel_count = 4; // there are four total neopixels in the chain
static const uint8_t neopixel_brightness = 12; // limit brightness (0-255)
Adafruit_NeoPixel neopixels(neopixel_count, neopixel_io, NEO_GRB + NEO_KHZ800);

static volatile float hbridge_duty_cycle_last_set = 0.0f;

static const int PWM_DEFAULT_RESOLUTION_BITS = 5; // lower allows for higher frequencies but less duty cycle resolution
const int PWM_MIN_RESOLUTION_BITS = 1;
const int PWM_MAX_RESOLUTION_BITS = 15;
static const uint32_t PWM_BASE_CLK_HZ = 80000000; // 80 MHz
static const uint32_t PWM_FREQ_DRV8770 = 100000; // 100 kHz for DRV8770 PWM
static const int PWM_CHANNEL_DRV8770_FORWARD = 2;
static const int PWM_CHANNEL_DRV8770_REVERSE = 3;
// const int PWM_MAX_CHANNELS = 8; // only using two channels on this board max, normal LED & buck_adjust

static const int i2c_sns_sda_io = 36;
static const int i2c_sns_scl_io = 35;
static const int i2c_sns_int_io = i2c_sns_interrupt_io; // 34

static const uint8_t ina228_adr = 0b01000000; // Table 7-2. Address Pins and Secondary Device Addresses
static const float ina228_rshunt = 0.001;
static const float ina228_max_current = 64.0f; // must be a 2^x, higher lowers resolution
static const float ina228_current_lsb = ina228_max_current / (1 << 19);  
static const uint16_t ina228_shunt_calibration_value = 13107.2e6 * ina228_current_lsb * ina228_rshunt;
static const float ina228_vbus_lsb = 195.3125e-6f;  // 195.3125 uV per bit
static const float ina228_vshunt_lsb = 312.5e-9f;    // 312.5 nV per bit
static const float ina228_vpower_lsb = 3.2f * ina228_current_lsb;  
static const float ina228_energy_lsb = 16 * 3.2 * ina228_current_lsb;  
static const float ina228_charge_lsb = ina228_current_lsb;  
static const uint16_t ina228_config_value = 0x8000;  
static const uint16_t ina228_adc_config_value = 0b1111000000000010; //0b 1111 000 000 000 010, continuous reading and 16 samples averaged
struct ina228_registerinfo { uint8_t address; uint8_t byte_size; bool is_signed; };
static const ina228_registerinfo ina228_reg_config = {0x00, 2, false}; 
static const ina228_registerinfo ina228_reg_adc_config = {0x01, 2, false}; 
static const ina228_registerinfo ina228_reg_shunt_cal = {0x02, 2, false}; 
static const ina228_registerinfo ina228_reg_vbus = {0x05, 3, false}; 
static const ina228_registerinfo ina228_reg_current = {0x07, 3, true}; 

static esp_adc_cal_characteristics_t adc_chars;
static bool adc_cal_initialized = false;
static float adc_cal_scale = 1.0f;
static float adc_cal_offset = 0.0f;

bool ina228_write_register(const ina228_registerinfo &reg, uint32_t value) {
  Wire.beginTransmission(ina228_adr);
  Wire.write(reg.address);
  for (int i = reg.byte_size - 1; i >= 0; --i) {
    Wire.write((value >> (8 * i)) & 0xFF);
  }
  return Wire.endTransmission() == 0;
}

bool ina228_read_register(const ina228_registerinfo &reg, int32_t *out_value) {
  Wire.beginTransmission(ina228_adr);
  Wire.write(reg.address);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  uint8_t requested = reg.byte_size;
  uint8_t received = Wire.requestFrom((int)ina228_adr, (int)requested);
  if (received != requested) {
    return false;
  }
  uint32_t value = 0;
  for (uint8_t i = 0; i < requested; ++i) {
    value = (value << 8) | (uint32_t)Wire.read();
  }
  if (reg.is_signed) {
    uint8_t bits = reg.byte_size * 8;
    uint32_t sign_mask = 1u << (bits - 1);
    if (value & sign_mask) {
      uint32_t extend_mask = ~((1u << bits) - 1u);
      value |= extend_mask;
    }
  }
  *out_value = (int32_t)value;
  return true;
}

void set_hbridge(float duty_cycle) {
  if (duty_cycle > +1.0f || duty_cycle < 0.0f) return; // reverse is not legal with the pumps we have
  if (duty_cycle == +1.0f) duty_cycle = 0.999f; // 100% duty cycle is not possible on this hbridge, must max at some high duty cycle
  
  hbridge_duty_cycle_last_set = duty_cycle; // Track commanded duty
  
  pinMode(drv87700_inha_io, OUTPUT);
  pinMode(drv87700_inla_io, OUTPUT);
  pinMode(drv87700_inhb_io, OUTPUT);
  pinMode(drv87700_inlb_io, OUTPUT);
  
  ledcWrite(PWM_CHANNEL_DRV8770_FORWARD, 0);
  ledcWrite(PWM_CHANNEL_DRV8770_REVERSE, 0);
  ledcDetachPin(drv87700_inha_io);
  ledcDetachPin(drv87700_inhb_io);

  if (duty_cycle == 0.0f) {
    digitalWrite(drv87700_inha_io, 0);
    digitalWrite(drv87700_inla_io, 0);
    digitalWrite(drv87700_inhb_io, 0);
    digitalWrite(drv87700_inlb_io, 0);
    Serial.printf("hbridge set");
    return;
  } 
  int resolutionBits = PWM_DEFAULT_RESOLUTION_BITS;
  while (resolutionBits > PWM_MIN_RESOLUTION_BITS) {
    uint32_t maxFreqForRes = PWM_BASE_CLK_HZ >> resolutionBits;
  if ((uint32_t)PWM_FREQ_DRV8770 <= maxFreqForRes) {
      break;
    }
    resolutionBits--;
  }
  if ((uint32_t)PWM_FREQ_DRV8770 > (PWM_BASE_CLK_HZ >> PWM_MIN_RESOLUTION_BITS)) {
    Serial.printf("ERROR: PWM frequency too high (max ~%u Hz)\n", PWM_BASE_CLK_HZ >> PWM_MIN_RESOLUTION_BITS);
    return;
  }
  ledcSetup(PWM_CHANNEL_DRV8770_FORWARD, PWM_FREQ_DRV8770, resolutionBits);
  ledcSetup(PWM_CHANNEL_DRV8770_REVERSE, PWM_FREQ_DRV8770, resolutionBits);
  uint32_t maxDuty = (1u << resolutionBits) - 1u;
  float abs_duty = duty_cycle >= 0.0f ? duty_cycle : -duty_cycle;
  uint32_t dutyValue = (uint32_t)(abs_duty * (float)maxDuty);
  // Forward: A high-side PWM, B low-side on, guaranteed (we always want it to go forwards)
  digitalWrite(drv87700_inla_io, 0);
  digitalWrite(drv87700_inhb_io, 0);
  digitalWrite(drv87700_inlb_io, 1);
  ledcWrite(PWM_CHANNEL_DRV8770_FORWARD, dutyValue);
  ledcAttachPin(drv87700_inha_io, PWM_CHANNEL_DRV8770_FORWARD);
  ledcWrite(PWM_CHANNEL_DRV8770_REVERSE, 0);
  ledcAttachPin(drv87700_inhb_io, PWM_CHANNEL_DRV8770_REVERSE);
  Serial.printf("hbridge set");
  return;
}

enum class HBridgeProfileState : uint8_t { Idle = 0, Running = 1 };
static HBridgeProfileState hbridge_profile_state = HBridgeProfileState::Idle;
static uint8_t hbridge_profile_ticks_remaining_100ms = 0;
static const float hbridge_profile_duty = 0.8f;

static void hbridge_profile_tick_100ms() {
  if (hbridge_profile_state != HBridgeProfileState::Running) {
    return;
  }
  if (hbridge_profile_ticks_remaining_100ms > 0) {
    hbridge_profile_ticks_remaining_100ms--;
  }
  if (hbridge_profile_ticks_remaining_100ms == 0) {
    set_hbridge(0.0f);
    hbridge_profile_state = HBridgeProfileState::Idle;
  }
}

void initiate_hbridge_profile() {
  set_hbridge(hbridge_profile_duty);
  hbridge_profile_ticks_remaining_100ms = 5; // total time is 100ms*ticks
  hbridge_profile_state = HBridgeProfileState::Running;
}

void setup_telemx_pins() {
  // set io_j3_p2_uart_fc2mcu_io13 and io_j3_p3_uart_mcu2fc_io14 to be internally pulled up
  pinMode(io_j3_p2_uart_fc2mcu_io13, INPUT_PULLUP);
  pinMode(io_j3_p3_uart_mcu2fc_io14, INPUT_PULLUP);
}

bool has_telemx_pin_rising_edge() {
  // return true if io_j3_p2_uart_fc2mcu_io13 or io_j3_p3_uart_mcu2fc_io14 has changed from state low to state high
  static bool initialized = false;
  static int last_io13 = HIGH;
  static int last_io14 = HIGH;
  int now_io13 = digitalRead(io_j3_p2_uart_fc2mcu_io13);
  int now_io14 = digitalRead(io_j3_p3_uart_mcu2fc_io14);
  if (!initialized) {
    last_io13 = now_io13;
    last_io14 = now_io14;
    initialized = true;
    return false;
  }
  bool rising = ((last_io13 == LOW) && (now_io13 == HIGH)) ||
                ((last_io14 == LOW) && (now_io14 == HIGH));
  last_io13 = now_io13;
  last_io14 = now_io14;
  return rising;
}

void init_adc_calibration() {
  analogReadResolution(12);
  analogSetPinAttenuation(vsns_vin_io, ADC_11db);
  analogSetPinAttenuation(vsns_bridge_io, ADC_11db);
  analogSetPinAttenuation(vsns_gdrive_io, ADC_11db);
  esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_12, ADC_WIDTH_BIT_12, 1100, &adc_chars);
  adc_cal_initialized = true;
}

float read_adc_voltage_uncalibrated(int pin) {
  int rawValue = analogRead(pin);
  if (adc_cal_initialized) {
    uint32_t mv = esp_adc_cal_raw_to_voltage(rawValue, &adc_chars);
    return mv / 1000.0f;
  }
  return (rawValue / 4095.0f) * 3.3f;
}

float read_analog_voltage(int pin) {
  // this function is meant to be used internally to this script and not be user accessible
  if (pin < 1 || pin > 20) {
    // ADC1 is (1-10) will work always
    // ADC2 pins (11-20) may not work correctly when WiFi is active
    Serial.println("ERROR: Invalid ADC pin. Valid ADC pins: 1-10 (ADC1), 11-20 (ADC2)");
    return -1.0;
  }
  float voltage = read_adc_voltage_uncalibrated(pin);
  voltage = (voltage * adc_cal_scale) + adc_cal_offset; // this calibration improves accuracy significantly
  return voltage;
}

void setup_ina228() {
  Wire.begin(i2c_sns_sda_io, i2c_sns_scl_io);
  bool ok = true;
  ok &= ina228_write_register(ina228_reg_config, ina228_config_value);
  ok &= ina228_write_register(ina228_reg_adc_config, ina228_adc_config_value);
  ok &= ina228_write_register(ina228_reg_shunt_cal, ina228_shunt_calibration_value);
  if (!ok) {
    Serial.println("ERROR: INA228 setup failed");
  } else {
    Serial.println("INA228 configured");
  }
}

bool calibrate_adc_using_ina228() {
  int32_t raw_vbus = 0;
  if (!ina228_read_register(ina228_reg_vbus, &raw_vbus)) {
    Serial.println("ERROR: INA228 read failed during ADC calibration");
    return false;
  }
  float vbus = (float)raw_vbus * ina228_vbus_lsb / 16.0f;
  if (vbus < 1.0f) {
    Serial.println("ERROR: not calibrating the adc with ina228 because no/low input detected so the calibration won't be good");
    return false;
  }
  float v_adc_expected = vbus * (vin_sns_bottom_resistor_value / vin_sns_sum_resistor_value);
  float v_adc_measured = 0.0f;
  const int samples = 16;
  for (int i = 0; i < samples; ++i) {
    v_adc_measured += read_adc_voltage_uncalibrated(vsns_vin_io);
    delay(2);
  }
  v_adc_measured /= (float)samples;
  if (v_adc_measured <= 0.0f) {
    Serial.println("ERROR: ADC calibration invalid measurement");
    return false;
  }
  adc_cal_scale = v_adc_expected / v_adc_measured;
  adc_cal_offset = 0.0f;
  Serial.printf("ADC cal scale=%.6f (vbus=%.3f V)\n", adc_cal_scale, vbus);
  return true;
}

void print_ina228_status() {
  int32_t raw_vbus = 0;
  int32_t raw_current = 0;
  int32_t raw_power = 0;
  bool ok = true;
  ok &= ina228_read_register(ina228_reg_vbus, &raw_vbus);
  ok &= ina228_read_register(ina228_reg_current, &raw_current);
  if (!ok) {
    Serial.println("ERROR: INA228 read failed");
    return;
  }
  float vbus = (float)raw_vbus * ina228_vbus_lsb / 16; // because the config i have averages 16 samples, this is needed
  float current = (float)raw_current * ina228_current_lsb / 16;
  Serial.printf("INA228 VBUS (%.3f) V\n", vbus);
  Serial.printf("INA228 CURR (%.3f) A\n", current);
  Serial.printf("INA228 POWR (%.3f) A\n", vbus*current);// doing this multiplication myself cuz it's easier 
  return;
}

void set_buck_disabled() {
  pinMode(buck_en_io, OUTPUT);
  digitalWrite(buck_en_io, 1);
  return; 
}

void set_buck_enabled() {
  pinMode(buck_en_io, OUTPUT);
  digitalWrite(buck_en_io, 0);
  return; 
}

bool is_buck_disabled() {
  return digitalRead(buck_en_io);
}

void print_voltages() {
  float v_adc_vin_vsns = read_analog_voltage(vsns_vin_io);
  float vin_sns_volts = (vin_sns_sum_resistor_value/vin_sns_bottom_resistor_value)*v_adc_vin_vsns;
  Serial.printf("VINPUT = %.3f V\n", vin_sns_volts);
  float v_adc_bridge_vsns = read_analog_voltage(vsns_bridge_io);
  float bridge_vsns_volts = (bridge_vsns_sum_resistor_value/bridge_vsns_bottom_resistor_value)*v_adc_bridge_vsns;
  Serial.printf("BRIDGE = %.3f V\n", bridge_vsns_volts);
  float v_adc_gdrive_vsns = read_analog_voltage(vsns_gdrive_io);
  float gdrive_vsns_volts = (gdrive_vsns_sum_resistor_value/gdrive_vsns_bottom_resistor_value)*v_adc_gdrive_vsns;
  Serial.printf("GDRIVE = %.3f V\n", gdrive_vsns_volts);
  return;
}

void print_binary_inputs() {
  Serial.printf("Buck Status (%s)\n", digitalRead(buck_pg_io) ? "Good" : "Bad");
  Serial.printf("MCU is Powerred from (%s) Input Power\n", digitalRead(lm66200_status_io) ? "XT30" : "USB-C");
  Serial.printf("Buck EN is (%s)\n", digitalRead(buck_en_io) ? "disabled" : "enabled");
  return;
}

void setup_secondary() {

}

void loop_secondary() {

}

void secondary_core_task(void *parameter) {
  setup_secondary();
  while (true) {
    loop_secondary();
    // Yield so WiFi/TCP tasks (typically on core 0) can run reliably.
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void setup_secondary_core_task() {
  xTaskCreatePinnedToCore(secondary_core_task, "secondary_core_task", 4096, nullptr, 1, nullptr, 0);
}

void setup_led_io() {
  pinMode(led_io, OUTPUT);
  digitalWrite(led_io, LOW);
}

void alternate_led_io_state() {
  static bool led_state = false;
  led_state = !led_state;
  digitalWrite(led_io, led_state ? HIGH : LOW);
}

// void is_wifi_connected() { return WiFi.status() == WL_CONNECTED; } // not working ? 

static volatile uint32_t last_update_packet_ms = 0;
static volatile bool has_received_update_packet = false;

static String format_uptime(uint32_t ms) {
  uint32_t total_seconds = ms / 1000;
  uint32_t seconds = total_seconds % 60;
  uint32_t minutes = (total_seconds / 60) % 60;
  uint32_t hours = (total_seconds / 3600);
  char buf[32];
  snprintf(buf, sizeof(buf), "%luh %lum %lus", (unsigned long)hours, (unsigned long)minutes, (unsigned long)seconds);
  return String(buf);
}

static bool read_ina228_vbus_current(float *out_vbus_v, float *out_current_a) {
  int32_t raw_vbus = 0;
  int32_t raw_current = 0;
  bool ok = true;
  ok &= ina228_read_register(ina228_reg_vbus, &raw_vbus);
  ok &= ina228_read_register(ina228_reg_current, &raw_current);
  if (!ok) {
    return false;
  }
  // because the config i have averages 16 samples, this is needed
  *out_vbus_v = (float)raw_vbus * ina228_vbus_lsb / 16.0f;
  *out_current_a = (float)raw_current * ina228_current_lsb / 16.0f;
  return true;
}

static void read_board_voltages(
  float *out_vin_v,
  float *out_bridge_v,
  float *out_gdrive_v,
  float *out_adc_vin_v,
  float *out_adc_bridge_v,
  float *out_adc_gdrive_v
) {
  float v_adc_vin_vsns = read_analog_voltage(vsns_vin_io);
  float v_adc_bridge_vsns = read_analog_voltage(vsns_bridge_io);
  float v_adc_gdrive_vsns = read_analog_voltage(vsns_gdrive_io);

  if (out_adc_vin_v) *out_adc_vin_v = v_adc_vin_vsns;
  if (out_adc_bridge_v) *out_adc_bridge_v = v_adc_bridge_vsns;
  if (out_adc_gdrive_v) *out_adc_gdrive_v = v_adc_gdrive_vsns;

  if (out_vin_v) *out_vin_v = (vin_sns_sum_resistor_value / vin_sns_bottom_resistor_value) * v_adc_vin_vsns;
  if (out_bridge_v) *out_bridge_v = (bridge_vsns_sum_resistor_value / bridge_vsns_bottom_resistor_value) * v_adc_bridge_vsns;
  if (out_gdrive_v) *out_gdrive_v = (gdrive_vsns_sum_resistor_value / gdrive_vsns_bottom_resistor_value) * v_adc_gdrive_vsns;
}

static void handle_update_packet() {
  last_update_packet_ms = millis();
  has_received_update_packet = true;
  server.send(200, "text/plain; charset=utf-8", "ok\n");
}

static void handle_initiate_profile() {
  initiate_hbridge_profile();
  server.send(200, "text/plain; charset=utf-8", "ran hbridge profile\n");
}

static void handle_calibrate_adc() {
  bool ok = calibrate_adc_using_ina228();
  if (ok) {
    server.send(200, "text/plain; charset=utf-8", "adc calibration ok\n");
  } else {
    server.send(500, "text/plain; charset=utf-8", "adc calibration failed\n");
  }
}

static void handle_set_hbridge() {
  if (!server.hasArg("duty")) {
    server.send(400, "text/plain; charset=utf-8", "missing 'duty' parameter\n");
    return;
  }

  const String duty_str = server.arg("duty");
  char *endp = nullptr;
  float duty = strtof(duty_str.c_str(), &endp);
  if (endp == duty_str.c_str()) {
    server.send(400, "text/plain; charset=utf-8", "invalid 'duty' value\n");
    return;
  }
  while (endp && *endp != '\0' && isspace((unsigned char)*endp)) {
    ++endp;
  }
  if (endp && *endp != '\0') {
    server.send(400, "text/plain; charset=utf-8", "invalid 'duty' value\n");
    return;
  }
  if (!isfinite(duty)) {
    server.send(400, "text/plain; charset=utf-8", "invalid 'duty' value\n");
    return;
  }

  // Clamp to a safe range.
  if (duty > 1.0f) duty = 1.0f;
  if (duty < -1.0f) duty = -1.0f;

  set_hbridge(duty);
  server.send(200, "text/plain; charset=utf-8", String("hbridge duty set to ") + String(duty, 3) + "\n");
}

static void handle_status_json() {
  uint32_t now_ms = millis();

  float vbus_v = 0.0f;
  float current_a = 0.0f;
  bool ina_ok = read_ina228_vbus_current(&vbus_v, &current_a);

  float vin_v = 0.0f, bridge_v = 0.0f, gdrive_v = 0.0f;
  float adc_vin_v = 0.0f, adc_bridge_v = 0.0f, adc_gdrive_v = 0.0f;
  read_board_voltages(&vin_v, &bridge_v, &gdrive_v, &adc_vin_v, &adc_bridge_v, &adc_gdrive_v);

  String json;
  json.reserve(512);
  json += "{";
  json += "\"uptime\":\"" + format_uptime(now_ms) + "\",";
  json += "\"vbus\":\"" + (ina_ok ? String(vbus_v, 3) : String("read failed")) + "\",";
  json += "\"current\":\"" + (ina_ok ? String(current_a, 3) : String("read failed")) + "\",";
  json += "\"buck_status\":\"" + String(digitalRead(buck_pg_io) ? "Good" : "Bad") + "\",";
  json += "\"mcu_power\":\"" + String(digitalRead(lm66200_status_io) ? "XT30 ?" : "USB-C ?") + "\","; //unsure if this is working
  json += "\"buck_en\":\"" + String(digitalRead(buck_en_io) ? "disabled" : "enabled") + "\",";
  json += "\"vin\":\"" + String(vin_v, 3) + "\",";
  json += "\"bridge\":\"" + String(bridge_v, 3) + "\",";
  json += "\"gdrive\":\"" + String(gdrive_v, 3) + "\",";
  json += "\"adc_vin\":\"" + String(adc_vin_v, 3) + "\",";
  json += "\"adc_bridge\":\"" + String(adc_bridge_v, 3) + "\",";
  json += "\"adc_gdrive\":\"" + String(adc_gdrive_v, 3) + "\"";
  json += "}";

  server.send(200, "application/json; charset=utf-8", json);
}

void handle_webpage_root() {
  uint32_t now_ms = millis();

  float vbus_v = 0.0f;
  float current_a = 0.0f;
  bool ina_ok = read_ina228_vbus_current(&vbus_v, &current_a);

  float vin_v = 0.0f, bridge_v = 0.0f, gdrive_v = 0.0f;
  float adc_vin_v = 0.0f, adc_bridge_v = 0.0f, adc_gdrive_v = 0.0f;
  read_board_voltages(&vin_v, &bridge_v, &gdrive_v, &adc_vin_v, &adc_bridge_v, &adc_gdrive_v);

  String html;
  html.reserve(3200);
  html += "<!doctype html><html><head>";
  html += "<meta charset='utf-8'>";
  html += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
  html += "<title>";
  html += board_name;
  html += "</title>";
  html += "<style>";
  html += "body{font-family:system-ui,Segoe UI,Roboto,Arial,sans-serif;margin:16px;max-width:900px}";
  html += "h1{margin:0 0 6px 0;font-size:20px}";
  html += ".sub{color:#555;margin:0 0 14px 0}";
  html += "table{border-collapse:collapse;width:100%}";
  html += "td{border-bottom:1px solid #e7e7e7;padding:10px 8px;vertical-align:top}";
  html += "td.k{width:45%;color:#333;font-weight:600}";
  html += "code{background:#f6f6f6;padding:2px 4px;border-radius:4px}";
  html += "</style></head><body>";

  html += "<h1>";
  html += board_name;
  html += "</h1>";
  html += "<p class='sub'>Firmware <code>";
  html += firmware_version;
  html += "</code> | Web at <code>http://";
  html += ipv4_address;
  html += "/</code></p>";

  html += "<table>";
  html += "<tr><td class='k'>Uptime</td><td><span id='uptime'>";
  html += format_uptime(now_ms);
  html += "</span></td></tr>";

  html += "<tr><td class='k'>INA228 VBUS</td><td><span id='vbus'>";
  if (ina_ok) html += String(vbus_v, 3); else html += "read failed";
  html += "</span> V</td></tr>";

  html += "<tr><td class='k'>INA228 Current</td><td><span id='current'>";
  if (ina_ok) html += String(current_a, 3); else html += "read failed";
  html += "</span> A</td></tr>";

  html += "<tr><td class='k'>Buck Status</td><td><span id='buck_status'>";
  html += (digitalRead(buck_pg_io) ? "Good" : "Bad");
  html += "</span></td></tr>";

  html += "<tr><td class='k'>MCU Input Power</td><td><span id='mcu_power'>";
  html += (digitalRead(lm66200_status_io) ? "XT30" : "USB-C");
  html += "</span></td></tr>";

  html += "<tr><td class='k'>Buck EN</td><td><span id='buck_en'>";
  html += (digitalRead(buck_en_io) ? "disabled" : "enabled");
  html += "</span></td></tr>";

  html += "<tr><td class='k'>ADC VINPUT</td><td>";
  html += "<span id='vin'>" + String(vin_v, 3) + "</span> V";
  html += " <span style='color:#666'>(adc <span id='adc_vin'>" + String(adc_vin_v, 3) + "</span> V)</span></td></tr>";

  html += "<tr><td class='k'>ADC BRIDGE</td><td>";
  html += "<span id='bridge'>" + String(bridge_v, 3) + "</span> V";
  html += " <span style='color:#666'>(adc <span id='adc_bridge'>" + String(adc_bridge_v, 3) + "</span> V)</span></td></tr>";

  html += "<tr><td class='k'>ADC GDRIVE</td><td>";
  html += "<span id='gdrive'>" + String(gdrive_v, 3) + "</span> V";
  html += " <span style='color:#666'>(adc <span id='adc_gdrive'>" + String(adc_gdrive_v, 3) + "</span> V)</span></td></tr>";

  html += "</table>";

  html += "<div style='margin-top:14px;display:flex;gap:10px;align-items:center;flex-wrap:wrap'>";
  html += "<button id='runBtn' style='padding:10px 14px;font-weight:600'>Run H-bridge profile</button>";
  html += "<button id='calBtn' style='padding:10px 14px;font-weight:600'>Calibrate ADC (INA228)</button>";
  html += "<label class='sub' style='display:flex;gap:8px;align-items:center'>";
  html += "H-bridge duty:";
  html += "<input id='duty' type='number' step='0.01' min='-1' max='1' value='0.00' style='width:110px;padding:8px'>";
  html += "</label>";
  html += "<button id='setBtn' style='padding:10px 14px;font-weight:600'>Set H-bridge</button>";
  html += "<span id='status' class='sub'></span>";
  html += "</div>";
  html += "<script>";
  html += "const b=document.getElementById('runBtn');";
  html += "const c=document.getElementById('calBtn');";
  html += "const x=document.getElementById('setBtn');";
  html += "const d=document.getElementById('duty');";
  html += "const s=document.getElementById('status');";
  html += "async function refreshStatus(){";
  html += "try{const r=await fetch('/status',{cache:'no-store'}); if(!r.ok) return; const j=await r.json();";
  html += "const set=(id,v)=>{const e=document.getElementById(id); if(e) e.textContent=v;};";
  html += "set('uptime',j.uptime);";
  html += "set('vbus',j.vbus);";
  html += "set('current',j.current);";
  html += "set('buck_status',j.buck_status);";
  html += "set('mcu_power',j.mcu_power);";
  html += "set('buck_en',j.buck_en);";
  html += "set('vin',j.vin);";
  html += "set('bridge',j.bridge);";
  html += "set('gdrive',j.gdrive);";
  html += "set('adc_vin',j.adc_vin);";
  html += "set('adc_bridge',j.adc_bridge);";
  html += "set('adc_gdrive',j.adc_gdrive);";
  html += "}catch(e){}";
  html += "}";
  html += "refreshStatus(); setInterval(refreshStatus,1000);";
  html += "b.addEventListener('click', async ()=>{";
  html += "b.disabled=true; s.textContent='Running profile...';";
  html += "try{const r=await fetch('/run_profile',{method:'POST'});";
  html += "s.textContent=r.ok?'Done':'Failed';}";
  html += "catch(e){s.textContent='Failed';}";
  html += "finally{b.disabled=false; setTimeout(()=>{s.textContent='';},1500);}";
  html += "});";
  html += "c.addEventListener('click', async ()=>{";
  html += "c.disabled=true; s.textContent='Calibrating...';";
  html += "try{const r=await fetch('/calibrate_adc',{method:'POST'});";
  html += "const t=await r.text(); s.textContent=r.ok?t.trim():'Failed';}";
  html += "catch(e){s.textContent='Failed';}";
  html += "finally{c.disabled=false; setTimeout(()=>{s.textContent='';},2000);}";
  html += "});";
  html += "x.addEventListener('click', async ()=>{";
  html += "x.disabled=true; s.textContent='Setting hbridge...';";
  html += "const v=d.value;";
  html += "try{const r=await fetch('/set_hbridge',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'duty='+encodeURIComponent(v)});";
  html += "const t=await r.text(); s.textContent=r.ok?t.trim():(t.trim()||'Failed');}";
  html += "catch(e){s.textContent='Failed';}";
  html += "finally{x.disabled=false; setTimeout(()=>{s.textContent='';},2000);}";
  html += "});";
  html += "</script>";
  html += "</body></html>";

  server.send(200, "text/html; charset=utf-8", html);
}

void setup_wifi() {
  WiFi.mode(WIFI_AP);
  IPAddress ap_ip;
  ap_ip.fromString(ipv4_address);
  IPAddress ap_gw = ap_ip;
  IPAddress ap_subnet(255, 255, 255, 0);
  if (!WiFi.softAPConfig(ap_ip, ap_gw, ap_subnet)) {
    Serial.println("ERROR: WiFi.softAPConfig failed");
  }
  bool ap_ok = false;
  if (password != nullptr && strlen(password) >= 8) { // SoftAP WPA2 password must be at least 8 characters on ESP32 Arduino core.
    ap_ok = WiFi.softAP(ssid, password, 1 /*channel*/, 0 /*hidden*/, 4 /*max conn*/);
  } else {
    Serial.println("WARN: AP password < 8 chars; starting OPEN network");
    ap_ok = WiFi.softAP(ssid, nullptr, 1 /*channel*/, 0 /*hidden*/, 4 /*max conn*/);
  }
  if (!ap_ok) {
    Serial.println("ERROR: WiFi.softAP failed");
  }
  Serial.print("AP SSID: ");
  Serial.println(ssid);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());
  ArduinoOTA.setTimeout(10*1000); // 10 second timeout prevents OTA from failing as much
  ArduinoOTA.setHostname(ota_name);
  // ArduinoOTA.setPassword(password); // considering connecting to the wifi network as enough of a password 
  ArduinoOTA.begin();
  server.on("/", handle_webpage_root);
  server.on("/update", handle_update_packet);
  server.on("/run_profile", HTTP_POST, handle_initiate_profile);
  server.on("/calibrate_adc", HTTP_POST, handle_calibrate_adc);
  server.on("/set_hbridge", HTTP_POST, handle_set_hbridge);
  server.on("/status", HTTP_GET, handle_status_json);
  server.begin();
}

void setup_serial() {
  Serial.begin(115200);
  delay(50);
}

void set_all_neopixels_blue() {
  for (uint8_t i = 0; i < neopixel_count; ++i) {
    neopixels.setPixelColor(i, neopixels.Color(0, 0, 255));
  }
  neopixels.show();
}

void set_all_neopixels_red() {
  for (uint8_t i = 0; i < neopixel_count; ++i) {
    neopixels.setPixelColor(i, neopixels.Color(255, 0, 0));
  }
  neopixels.show();
}

void setup_neopixels() {
  neopixels.begin();
  neopixels.setBrightness(neopixel_brightness);
  neopixels.clear();
  neopixels.show();
}

void update_neopixels() {
  // neopixel1: voltage bus from INA228 VBUS
  uint32_t c0 = neopixels.Color(255, 0, 255); // magenta = INA read failed
  float vbus_v = 0.0f;
  float current_a = 0.0f;
  if (read_ina228_vbus_current(&vbus_v, &current_a)) {
    if (vbus_v >= 30.0f) {
      c0 = neopixels.Color(0, 255, 0);        // green
    } else if (vbus_v >= 13.0f) {
      c0 = neopixels.Color(255, 160, 0);      // yellow-ish
    } else {
      c0 = neopixels.Color(255, 0, 0);        // red
    }
  }
  neopixels.setPixelColor(0, c0);
  // neopixel2: bridge / buck power-good
  uint32_t c1 = digitalRead(buck_pg_io) ? neopixels.Color(0, 255, 0) : neopixels.Color(255, 0, 0);
  neopixels.setPixelColor(1, c1);
  // neopixel3: blue if hbridge duty is very low, green otherwise (indicates running)
  float duty = hbridge_duty_cycle_last_set;
  uint32_t c2 = (fabsf(duty) < 0.1) ? neopixels.Color(0, 0, 255) : neopixels.Color(0, 255, 0);
  neopixels.setPixelColor(2, c2);
  // neopixel4: WiFi client connected to our AP
  bool has_station = (WiFi.getMode() & WIFI_AP) && (WiFi.softAPgetStationNum() > 0);
  uint32_t c3 = has_station ? neopixels.Color(0, 255, 0) : neopixels.Color(255, 0, 0);
  neopixels.setPixelColor(3, c3);
  neopixels.show();
}

void reenable_buck_if_required() {
  // NOT SURE IF I NEED THIS BUT MIGHT BE NICE FOR FAULT HANDLING
  // Serial.printf("Buck Status (%s)\n", digitalRead(buck_pg_io) ? "Good" : "Bad");
  // Serial.printf("Buck EN is (%s)\n", digitalRead(buck_en_io) ? "disabled" : "enabled");
  if (!digitalRead(buck_pg_io)) { // if buck is dead (usually this will not be the case making this function a quick call)
    if (!digitalRead(buck_en_io)) { // if we want the buck to be on before the function was called
      set_buck_disabled(); // disable it quickly
      delay(50); // turn it back on after
      set_buck_enabled();
    }
  }
}

void setup() {  
  setup_serial(); // non-blocking
  setup_neopixels();
  set_all_neopixels_red(); // indicate setup initiated 
  set_buck_disabled(); // make sure that at the start of this code this is disabled (in case micro was commanding a weird state before)
  delay(5000); // wait for pre-charge to finish or connector debouncing to stop 
  setup_led_io();
  setup_telemx_pins(); // enable internal pullups
  setup_ina228();
  init_adc_calibration();
  set_buck_enabled();
  // calibrate_adc_using_ina228(); // used by the web interface
  // setup_secondary_core_task(); // don't want to use this to keep the wifi going quickly 
  setup_wifi(); // non-blocking
  set_all_neopixels_blue(); // indicate setup successfully
  delay(500); // make it obvious that setup is completed before moving onto normal loop
}

void loop() {
  static uint32_t last_500ms_call = 0;
  static uint32_t last_200ms_call = 0;
  static uint32_t last_100ms_call = 0;
  uint32_t now = millis();
  if (now - last_500ms_call >= 500) {
    last_500ms_call = now;
    alternate_led_io_state();
    reenable_buck_if_required();
  }
  if (now - last_200ms_call >= 200) {
    last_200ms_call = now;
    update_neopixels();
    if (has_telemx_pin_rising_edge()) initiate_hbridge_profile();
  }
  if (now - last_100ms_call >= 100) {
    last_100ms_call = now;
    hbridge_profile_tick_100ms();
  }
  ArduinoOTA.handle();
  server.handleClient();
}
