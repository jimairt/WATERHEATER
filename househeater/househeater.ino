/*
  ESP32 WROOM — PWM Heater Controller
  Inputs: two 50k NTC thermistors ("50k RTDs"; defaults assume NTC 50k@25°C, ~7k@60°C)
          one Hall-effect pulse flow sensor (open-collector / push-pull)
  Control: MQTT command topics to set PWM %, ramp time (1–3 s), K-factor (pulses/L), and thermistor params
  Telemetry: temps (C/F), flow (L/min), total volume (L), PWM duty, raw readings
  Output: PWM on a MOSFET gate (LOW-VOLTAGE DC heater assumed)

  Toolchain: Arduino-ESP32 core (3.x). Libraries: WiFi.h, PubSubClient.h
  Safety: This example assumes a low-voltage DC heater. Do NOT drive mains loads with this sketch as-is.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>

// WiFi & MQTT
const char* WIFI_SSID     = "MamaMia";
const char* WIFI_PASS     = "Pecho4Peace!";
const char* MQTT_HOST     = "192.168.68.115";   // broker
const uint16_t MQTT_PORT  = 1883;
const char* MQTT_USER     = nullptr;          // or "user"
const char* MQTT_PASS     = nullptr;          // or "pass"
const String mqtt_base = "househeater"; // ensure this is set

// Pins (change as needed; use ADC1 pins for reliable WiFi coexistence)
const int PIN_TH1   = 34;   // ADC1_CH6 (input only)
const int PIN_TH2   = 35;   // ADC1_CH7 (input only)
const int PIN_FLOW  = 36;   // pulse input (has internal pull-up option)adc1-0 GPIO36 PIN_VP adc 1-3 is gpIo 39 on pin VN
const int PIN_PWM   = 26;   // LEDC capable-

const int LEDC_FREQ_HZ   = 5000;
const int LEDC_RES_BITS = 8;
int pin25_duty = 0; //variable,can be changed
const int PIN_ENABLE = 33;
 

// Thermistor network: NTC to GND, pull-up to 3.3V, divider node to ADC pin
struct ThermistorCfg {
  float R_pullup = 47000.0f;  // ohms
  float R25      = 50000.0f;  // ohms at 25°C
  float Beta     = 0.0f;      // if 0 => computed at setup from R25/R60
  float R_at_60C = 7000.0f;   // ohms at 60°C used to estimate Beta
};
ThermistorCfg th1_cfg, th2_cfg;

// Flow sensor
volatile uint32_t flow_pulse_count = 0;       // incremented in ISR
float k_pulses_per_liter = 562.0f;            // K-factor; adjust to your sensor

uint32_t tele_period_ms   = 2000;             // publish every 5s

WiFiClient wifi;
PubSubClient mqtt(wifi);

// PWM control
bool output_enable = false;        // must be true to drive PWM
float target_pwm_pct = 50.0f;       // 0..100
float current_pwm_pct = 0.f;      // ramps toward target
uint32_t ramp_time_ms = 100;      // 1–3000 ms

// ---- Auto temperature control (PI) ----
bool  auto_enable      = true;     // auto temp control on/off
int   outlet_sensor    = 1;        // 1=TH1, 2=TH2 (which one is outlet?)
float setpointC        = 50.0f;    // default outlet temp setpoint (°C)
float deadbandC        = 0.5f;     // ± deadband where error=0

// PI gains (tune to taste)
float Kp = 15.2f;                   // proportional gain (% per °C)
float Ki = 0.24f;                  // integral gain (% per °C·s)
float integ = 0.0f;                // integrator state (in “% units”)
float integ_limit = 100.0f;        // anti-windup clamp

// control timing
const uint32_t CTRL_PERIOD_MS = 500; // PI updates @ 0.5 Hz
uint32_t last_ctrl_ms = 0;

// ---- SAFETY: Low-flow cutback ----
float safety_min_flow_lpm   = 0.50f;  // trip threshold (L/min)
float safety_flow_trip_s    = 2.0f;   // must stay below threshold this long to trip
bool  flow_fault_active    = false;  // latched until cleared via MQTT
uint32_t low_flow_ms_accum  = 0;      // accumulates time below threshold

// Filtering
struct EMA { float y=0; bool init=false; } th1_ema, th2_ema;
const float ADC_EMA_ALPHA = 0.2f;  // simple smoothing

static inline float adc_to_voltage(int adc_raw) {
  // Arduino-ESP32 returns 12-bit (0..4095) by default; scale to 0..3.3V
  return (3.3f * adc_raw) / 4095.0f;
}

static float divider_to_Rntc(float v_out, float v_in, float R_pullup) {
  v_out = constrain(v_out, 0.001f, v_in - 0.001f);
  return R_pullup * (v_out / (v_in - v_out));
}

static float beta_to_tempC(float R, float R25, float Beta) {
  const float T0 = 273.15f + 25.0f;
  float invT = (1.0f/T0) + (1.0f/Beta) * logf(R / R25);
  return (1.0f/invT) - 273.15f;
}

static float estimate_beta_from_two_points(float R25, float T25C, float R2, float T2C) {
  float T1 = 273.15f + T25C;
  float T2 = 273.15f + T2C;
  return logf(R25 / R2) / ( (1.0f/T1) - (1.0f/T2) );
}

/*************************  --- ISR ---  *************************/
void IRAM_ATTR flow_isr() {
  flow_pulse_count++;
}

/*************************  --- MQTT TOPIC UTILS ---  *************************/
String t_cmd(const char* leaf) { return mqtt_base + "/cmd/" + leaf; }
String t_tele(const char* leaf){ return mqtt_base + "/tele/" + leaf; }
String t_stat(const char* leaf){ return mqtt_base + "/stat/" + leaf; }

/*************************  --- WIFI + MQTT ---  *************************/
void ensure_wifi() {
  if (WiFi.status() == WL_CONNECTED) return;
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting WiFi");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println(" OK");
}

void on_mqtt_msg(char* topic, byte* payload, unsigned int len) {
  String t(topic);
  String s; s.reserve(len+1);
  for (unsigned i = 0; i < len; i++) s += (char)payload[i];
  

  auto asFloat = [&](float& out){ out = s.toFloat(); return true; };
  auto asBool  = [&](bool& out){ out = (s == "1" || s.equalsIgnoreCase("true") || s.equalsIgnoreCase("on")); return true; };

  if (t == t_cmd("enable")) {
    asBool(output_enable);
  } else if (t == t_cmd("pwm_percent")) {
    float v; if (asFloat(v)) target_pwm_pct = constrain(v, 0.0f, 100.0f);
  } else if (t == t_cmd("ramp_ms")) {
    float v; if (asFloat(v)) ramp_time_ms = constrain((uint32_t)v, 100u, 3000u);
  } else if (t == t_cmd("k_factor")) {
    float v; if (asFloat(v)) k_pulses_per_liter = max(1.0f, v);
  } else if (t == t_cmd("th1/Rpullup")) {
    float v; if (asFloat(v)) th1_cfg.R_pullup = max(1000.0f, v);
  } else if (t == t_cmd("th1/R25")) {
    float v; if (asFloat(v)) th1_cfg.R25 = max(1000.0f, v);
  } else if (t == t_cmd("th1/Beta")) {
    float v; if (asFloat(v)) th1_cfg.Beta = max(500.0f, v);
  } else if (t == t_cmd("th2/Rpullup")) {
    float v; if (asFloat(v)) th2_cfg.R_pullup = max(1000.0f, v);
  } else if (t == t_cmd("th2/R25")) {
    float v; if (asFloat(v)) th2_cfg.R25 = max(1000.0f, v);
  } else if (t == t_cmd("th2/Beta")) {
    float v; if (asFloat(v)) th2_cfg.Beta = max(500.0f, v);
  } else if (t == t_cmd("auto/enable")) {
    bool b; if (asBool(b)) auto_enable = b;
  } else if (t == t_cmd("auto/outlet_sensor")) {
    float v; if (asFloat(v)) outlet_sensor = (v >= 2 ? 2 : 1);
  } else if (t == t_cmd("auto/setpoint_c")) {
    float v; if (asFloat(v)) setpointC = v;
  } else if (t == t_cmd("auto/setpoint_f")) {
    float v; if (asFloat(v)) setpointC = (v - 32.0f) * 5.0f/9.0f;
  } else if (t == t_cmd("auto/kp")) {
    float v; if (asFloat(v)) Kp = v;
  } else if (t == t_cmd("auto/ki")) {
    float v; if (asFloat(v)) Ki = v;
  } else if (t == t_cmd("auto/deadband_c")) {
    float v; if (asFloat(v)) deadbandC = max(0.0f, v);
  
  } else if (t == t_cmd("safety/min_flow_lpm")) {
    float v; if (asFloat(v)) safety_min_flow_lpm = max(0.0f, v);
  } else if (t == t_cmd("safety/flow_trip_s")) {
    float v; if (asFloat(v)) safety_flow_trip_s = max(0.1f, v);  
}
}
void ensure_mqtt() {
  if (mqtt.connected()) return;
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(on_mqtt_msg);
  Serial.print("Connecting MQTT");
  while (!mqtt.connected()) {
    if (mqtt.connect("househeater", MQTT_USER, MQTT_PASS)) break;
    Serial.print("."); delay(500);
  }
  Serial.println(" OK");

  // Subscriptions
  mqtt.subscribe(t_cmd("enable").c_str());
  mqtt.subscribe(t_cmd("pwm_percent").c_str());
  mqtt.subscribe(t_cmd("ramp_ms").c_str());
  mqtt.subscribe(t_cmd("k_factor").c_str());

  mqtt.subscribe(t_cmd("th1/Rpullup").c_str());
  mqtt.subscribe(t_cmd("th1/R25").c_str());
  mqtt.subscribe(t_cmd("th1/Beta").c_str());
  mqtt.subscribe(t_cmd("th2/Rpullup").c_str());
  mqtt.subscribe(t_cmd("th2/R25").c_str());
  mqtt.subscribe(t_cmd("th2/Beta").c_str());








  // Auto control topics
  mqtt.subscribe(t_cmd("auto/enable").c_str());
  mqtt.subscribe(t_cmd("auto/outlet_sensor").c_str());
  mqtt.subscribe(t_cmd("auto/setpoint_c").c_str());
  mqtt.subscribe(t_cmd("auto/setpoint_f").c_str());
  mqtt.subscribe(t_cmd("auto/kp").c_str());
  mqtt.subscribe(t_cmd("auto/ki").c_str());
  mqtt.subscribe(t_cmd("auto/deadband_c").c_str());

  // Safety topics
  mqtt.subscribe(t_cmd("safety/min_flow_lpm").c_str());
  mqtt.subscribe(t_cmd("safety/flow_trip_s").c_str());
  mqtt.subscribe(t_cmd("safety/clear_faults").c_str());

  // Announce
  String hello = String("online; ip=") + WiFi.localIP().toString();
  mqtt.publish(t_stat("status").c_str(), hello.c_str(), true);
}

/*************************  --- SETUP ---  *************************/
void setup() {
  Serial.begin(115200);
  delay(200);


//enable pin
pinMode(PIN_ENABLE, OUTPUT);
digitalWrite(PIN_ENABLE, LOW); // default LOW on startup

  // PWM (LEDC)
  ledcAttach(PIN_PWM, LEDC_FREQ_HZ, LEDC_RES_BITS);
  ledcWrite(PIN_PWM, 0);

  // Estimate default Beta if not specified
  if (th1_cfg.Beta <= 0) th1_cfg.Beta = estimate_beta_from_two_points(th1_cfg.R25, 25.0f, th1_cfg.R_at_60C, 60.0f);
  if (th2_cfg.Beta <= 0) th2_cfg.Beta = estimate_beta_from_two_points(th2_cfg.R25, 25.0f, th2_cfg.R_at_60C, 60.0f);

  // ADC config
  analogReadResolution(12); // 0..4095
  analogSetPinAttenuation(PIN_TH1, ADC_11db); // up to ~3.3V
  analogSetPinAttenuation(PIN_TH2, ADC_11db);

  // Flow input
  pinMode(PIN_FLOW, INPUT_PULLUP); // most Hall sensors are open-collector
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW), flow_isr, RISING);

  ensure_wifi();
  ensure_mqtt();
}

/*************************  --- HELPERS ---  *************************/
float sample_tempC(int adc_pin, EMA &ema, const ThermistorCfg &cfg) {
    const int N = 8; // oversample
    uint32_t acc = 0;
    for (int i=0; i < N; i++) acc += analogRead(adc_pin);
    float adc = acc / (float)N;
    if (!ema.init) { ema.y = adc; ema.init = true; }
    ema.y = ADC_EMA_ALPHA * adc + (1.0f - ADC_EMA_ALPHA) * ema.y;

    float v = adc_to_voltage((int)ema.y);
    float Rntc = divider_to_Rntc(v, 3.3f, cfg.R_pullup);
    float tC = beta_to_tempC(Rntc, cfg.R25, cfg.Beta);
    return tC;
}

void apply_pwm_ramp() {
  static uint32_t last_ms = millis();
  uint32_t now = millis();
  uint32_t dt = now - last_ms; last_ms = now;

  if (ramp_time_ms < 100) ramp_time_ms = 100;    // sanity
  float step_per_ms = 100.0f / (float)ramp_time_ms; // % per ms to go 0->100 in ramp_time
  float diff = target_pwm_pct - current_pwm_pct;
  float max_step = step_per_ms * dt;
  if (diff > max_step) diff = max_step; 
  else if (diff < -max_step) diff = -max_step;
  current_pwm_pct = constrain(current_pwm_pct + diff, 0.0f, 100.0f);

  int duty_counts = (int)lroundf( (current_pwm_pct / 100.0f) * ((1 << LEDC_RES_BITS)-1) );
  if (!output_enable || flow_fault_active) duty_counts = 0; // force off on fault
  ledcWrite(PIN_PWM, duty_counts);
   pin25_duty = duty_counts; // <--- update global variable

mqtt.publish(t_tele("pin25_duty").c_str(), String(duty_counts).c_str(), false);

}
/*************************  --- LOOP ---  *************************/
void loop() {
  ensure_wifi();
  ensure_mqtt();
  mqtt.loop();


//delay(500); // half a second delay at end of loop for easier reading

  // Sense
  float t1C = sample_tempC(PIN_TH1, th1_ema, th1_cfg);
  float t2C = sample_tempC(PIN_TH2, th2_ema, th2_cfg);

  // Flow calculation once per telemetry period
  static uint32_t last_pub_ms = 0; static uint32_t last_pulses = 0; static float total_L = 0;
  uint32_t now = millis();

  // ---- PI temperature control -> target_pwm_pct ----
  float t_outC = (outlet_sensor == 1) ? t1C : t2C;
  if (auto_enable && output_enable && (now - last_ctrl_ms >= CTRL_PERIOD_MS)) {
    float err = setpointC - t_outC;
    if (fabsf(err) < (deadbandC * 0.5f)) err = 0.0f;
    float dt = (now - last_ctrl_ms) / 1000.0f;
    integ += err * dt * Ki;
    integ = constrain(integ, -integ_limit, +integ_limit);
    float u = (Kp * err) + integ;            // % command
    target_pwm_pct = constrain(u, 0.0f, 100.0f);
    last_ctrl_ms = now;
  }

  // PWM ramp
  apply_pwm_ramp();

  if (now - last_pub_ms >= tele_period_ms) {
    uint32_t pulses = flow_pulse_count; // read atomically on 32-bit ESP32
    uint32_t dpulses = pulses - last_pulses; last_pulses = pulses;
    float seconds = (now - last_pub_ms) / 1000.0f;
    last_pub_ms = now;

    float liters = dpulses / k_pulses_per_liter;
    total_L += liters;
    float lpm = (seconds > 0) ? (liters * 60.0f / seconds) : 0.0f;

    // ---- SAFETY evaluation: low flow latch ----
    if (lpm < safety_min_flow_lpm) {
      low_flow_ms_accum += (uint32_t)(seconds * 1000.0f);
      if (low_flow_ms_accum >= (uint32_t)(safety_flow_trip_s * 1000.0f)) {
        flow_fault_active = true;
      }
   } else {
  low_flow_ms_accum = 0; // recovered
  flow_fault_active = false; // automatically clear fault when flow is back
}

 digitalWrite(PIN_ENABLE, output_enable ? HIGH : LOW);

   // Publish telemetry (retain=false)

// Publish telemetry to individual topics


mqtt.publish(t_tele("t1_c").c_str(), String(t1C, 2).c_str(), false);
mqtt.publish(t_tele("t1_f").c_str(), String(t1C*9.0f/5.0f + 32.0f, 2).c_str(), false);
mqtt.publish(t_tele("t2_c").c_str(), String(t2C, 2).c_str(), false);
mqtt.publish(t_tele("t2_f").c_str(), String(t2C*9.0f/5.0f + 32.0f, 2).c_str(), false);
mqtt.publish(t_tele("t_out_c").c_str(), String(t_outC, 2).c_str(), false);
mqtt.publish(t_tele("t_out_f").c_str(), String(t_outC*9.0f/5.0f + 32.0f, 2).c_str(), false);
mqtt.publish(t_tele("setpoint_c").c_str(), String(setpointC, 2).c_str(), false);
mqtt.publish(t_tele("setpoint_f").c_str(), String(setpointC*9.0f/5.0f + 32.0f, 2).c_str(), false);
mqtt.publish(t_tele("auto_enable").c_str(), String(auto_enable ? 1 : 0).c_str(), false);
mqtt.publish(t_tele("outlet_sensor").c_str(), String(outlet_sensor).c_str(), false);
mqtt.publish(t_tele("kp").c_str(), String(Kp, 3).c_str(), false);
mqtt.publish(t_tele("ki").c_str(), String(Ki, 4).c_str(), false);
mqtt.publish(t_tele("flow_lpm").c_str(), String(lpm, 3).c_str(), false);
mqtt.publish(t_tele("volume_l").c_str(), String(total_L, 3).c_str(), false);
mqtt.publish(t_tele("pwm_pct").c_str(), String(current_pwm_pct, 2).c_str(), false);
mqtt.publish(t_tele("pwm_target").c_str(), String(target_pwm_pct, 2).c_str(), false);
mqtt.publish(t_tele("enable").c_str(), String(output_enable ? 1 : 0).c_str(), false);
mqtt.publish(t_tele("k_factor").c_str(), String(k_pulses_per_liter, 2).c_str(), false);
mqtt.publish(t_tele("ramp_ms").c_str(), String(ramp_time_ms).c_str(), false);
mqtt.publish(t_tele("pulses").c_str(), String(pulses).c_str(), false);
mqtt.publish(t_tele("flow_fault").c_str(), String(flow_fault_active ? 1 : 0).c_str(), false);
mqtt.publish(t_tele("min_flow_lpm").c_str(), String(safety_min_flow_lpm, 3).c_str(), false);
mqtt.publish(t_tele("flow_trip_s").c_str(), String(safety_flow_trip_s, 2).c_str(), false);
mqtt.publish(t_tele("low_flow_ms").c_str(), String(low_flow_ms_accum).c_str(), false);

  Serial.println("MQTT NOT CONNECTED!");
} else {
  Serial.println("MQTT IS CONNECTED!");
}







  
  delay(5); // small yield
}
