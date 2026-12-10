// NEW CONTROL MODEL
// Pressure is the process variable (measured pressure).
// Flow is used to calculate the pressure target from application rate, speed, and width.
// This file is based on the established controller but uses:
//   Q_target = R × v × W × 60
//   P_target = P_ref × (Q_target / Q_ref)^2

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include "driver/pulse_cnt.h"

// =====================================================
// 1. SETTINGS
// =====================================================
// --- network
const char* WIFI_SSID = "ProviderMTN";
const char* WIFI_PASS = "Provideo@";
const char* MQTT_HOST = "m713284d.ala.us-east-1.emqxsl.com";
const int   MQTT_PORT = 8883;
const char* MQTT_USER = "esp32";
const char* MQTT_PASS = "esp32_data";
const String PREFIX   = "myplant-7f3k9q";
const char* CA_CERT = R"EOF(
-----BEGIN CERTIFICATE-----
MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh
MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3
d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH
MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT
MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j
b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG
9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI
2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx
1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ
q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz
tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ
vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP
BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV
5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY
1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4
NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG
Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91
8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe
pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl
MrY=
-----END CERTIFICATE-----
)EOF";

// --- pins (all ADC pins are ADC1, so they work while WiFi is on)
const int PIN_BATTERY  = 34;   // input only
const int PIN_PRESSURE = 35;   // input only
const int PIN_TEMP     = 32;   // optional pump temperature sensor
const int PIN_TACH     = 27;   // speed pulses
const int VALVE_RELAY1 = 16;
const int VALVE_RELAY2 = 17;
const int PIN_FLOW     = 26;   // flow pulses
const int PIN_PUMP     = 25;   // pump relay
const int PIN_LEVEL_LOW  = 4;  // 
const int PIN_LEVEL_HIGH = 13; // 
const int LEVEL_INPUT_MODE = INPUT_PULLUP;
const uint32_t LEVEL_DEBOUNCE_MS = 2000;

// All valve relays are input-low: LOW energizes the relay, HIGH releases it.
const int VALVE_ON  = LOW;
const int VALVE_OFF = HIGH;
const bool RELAY_ACTIVE_LOW = false; 
const unsigned long VALVE_TRAVEL_TIME = 5000;


// --- battery 
const float BATT_DIVIDER = (45390.0f + 9920.0f) / 9920.0f;
const float BATT_CAL     = 1.000f;
const float BATTERY_STANDBY_PCT = 20.0f;
struct BP { float v, pct; };
const BP CHART[] = {{14.6,100},{13.6,100},{13.4,90},{13.3,80},{13.2,70},
                    {13.1,60},{13.0,45},{12.9,30},{12.8,20},{12.0,10},{10.0,0}};
const int CHART_N = sizeof(CHART) / sizeof(CHART[0]);

// --- pressure transducer (0.5-4.5 V / 200 PSI, 10k+20k divider)
const float P_DIVIDER = (10000.0f + 20000.0f) / 20000.0f;
const float P_V0 = 0.5f, P_V1 = 4.5f, P_FULL = 200.0f;
const float P_ALPHA = 0.2f;
// ESP32 ADC1 with 11 dB attenuation: valid sensor voltage range is 0..3.6 V.
const float SENSOR_V_MIN = 0.0f, SENSOR_V_MAX = 3.6f;

// --- speed (tach)
// --- speed (push-button style pulse counting)
const float    PULSES_PER_REV   = 4.0f;
const float    WHEEL_DIAMETER_IN = 15.0f;
const float    WHEEL_DIAMETER_M  = WHEEL_DIAMETER_IN * 0.0254f;
const float    WHEEL_CIRC_M      = PI * WHEEL_DIAMETER_M;
const uint32_t SPEED_WINDOW_MS   = 3000;
const uint32_t TACH_DEBOUNCE_US  = 20000;   // 20 ms, tune for your sensor
const float    SPEED_ALPHA       = 0.3f;
const int      TACH_INPUT_MODE   = INPUT; // use INPUT if you rely only on an external pull-up
const bool  USE_FIXED_SPEED = false;        // was true; false enables the real sensor
const float FIXED_SPEED_KMH = 3.0f;
const float FIXED_SPEED_MPS = FIXED_SPEED_KMH / 3.6f;
const uint32_t SPEED_STALL_TIMEOUT_MS = 6000;
volatile uint32_t lastPulseMs = 0;       // time of last valid tach pulse
volatile bool pendingStallEvent = false; // consumed by netTask

// --- flow sensor
const float PULSES_PER_LITRE = 450.0f;

// --- pressure/flow reference control
// R is the commanded application rate in L/m².
// Q_target = R × speed × W × 60, with speed in m/s and W in metres.
const float MAX_APPLICATION_RATE_L_PER_M2 = 10.0f;
const float APPLICATION_WIDTH_M = 0.05f;             // W: change to the actual swath width
const float REFERENCE_PRESSURE_PSI = 10.0f;         // P_ref: changeable reference pressure
const float REFERENCE_FLOW_LPM = 3.3f;             // Q_ref: changeable reference flow
const float MAX_FLOW_LPM = 50.0f;                   // physical flow safety cap
const float MIN_SPEED_MPS = 0.05f;
const float REGULATOR_PSI = 50.0f;
const float P_MIN = 1.0f;
const float P_MAX = REGULATOR_PSI - 5.0f;
const float HYST = 1.0f;
const uint32_t PUMP_MIN_DWELL_MS = 2000;

// --- protection
// Leave HAVE_TEMP_SENSOR false until a real sensor and readPumpTempC() are fitted.
// When false, no temperature reading or temperature trip is required for operation.
const bool HAVE_TEMP_SENSOR  = false;
const bool HAVE_LEVEL_SENSOR = true;
const float PUMP_TEMP_MAX_C         = 70.0f;

// =====================================================
// 2. STATE
// =====================================================
enum Mode {
  MODE_STANDBY,
  MODE_CIRCULATE,
  MODE_FILL,
  MODE_SPRAY
};

const char* MODE_NAMES[] = {
  "standby",
  "circulate",
  "fill",
  "spray"
};
enum Trip { TRIP_NONE, TRIP_OVERPRESSURE, TRIP_PUMP_TEMP, TRIP_WATER_LOW,
            TRIP_SENSOR_FAULT, TRIP_BATTERY_LOW };

const char* TRIP_NAMES[] = {"none", "overpressure", "pump_temp", "water_low",
                            "sensor_fault", "battery_low"};

volatile float setpointLpm   = 0.0f; // R, application rate in L/m²
volatile Mode  requestedMode = MODE_STANDBY;
volatile Trip pendingTripEvent = TRIP_NONE;

Mode activeMode = MODE_STANDBY;
Trip trip = TRIP_NONE;
bool pumpOn = false, sprayActive = false, flowLimited = false;
uint32_t lastPumpChange = 0;

float batteryV = 0, batteryPct = 0;
float pressurePsi = 0, pressureSensorV = 0, pumpTempC = NAN;
float speedMps = 0, distanceM = 0;
float flowLpm = 0, litresTotal = 0;
float targetFlowLpm = 0, pressureTargetPsi = 0;
uint32_t speedPulseCount = 0;
float speedRpm = 0;

// Circulation pump timer
const uint32_t CIRCULATE_PUMP_TIME_MS = 60000; // 1 min 

bool circulatePumpActive = false;
bool circulatePumpFinished = false;
unsigned long circulatePumpStarted = 0;
volatile bool circulateRestartRequest = false;  // set by MQTT task, consumed in loop()



const float BATTERY_RESUME_PCT = 25.0f;   // must recover above this to clear the trip (tune)
bool batteryBlocked = false;
// =====================================================
// 3. VALVE MOVEMENT AND OPTIONAL SENSORS
// =====================================================
void valveMotorOff() {
  digitalWrite(VALVE_RELAY1, VALVE_OFF);
  digitalWrite(VALVE_RELAY2, VALVE_OFF);
}

enum ValveState {
  VALVE_IDLE,
  VALVE_MOVING
};

ValveState valveState = VALVE_IDLE;

Mode valveTargetMode = MODE_STANDBY;

uint32_t valveMoveStarted = 0;



void setValvePosition(Mode m) {

  switch (m) {

    case MODE_STANDBY:
      digitalWrite(VALVE_RELAY1, VALVE_OFF);
      digitalWrite(VALVE_RELAY2, VALVE_OFF);
      break;

    case MODE_CIRCULATE:
      digitalWrite(VALVE_RELAY1, VALVE_OFF);
      digitalWrite(VALVE_RELAY2, VALVE_OFF);
      break;

    case MODE_FILL:
      digitalWrite(VALVE_RELAY1, VALVE_OFF);
      digitalWrite(VALVE_RELAY2, VALVE_OFF);
      break;

    case MODE_SPRAY:
      digitalWrite(VALVE_RELAY1, VALVE_ON);
      digitalWrite(VALVE_RELAY2, VALVE_ON);
      break;
  }
}


bool waterLevelLow();

bool modeAllowsSpray() {
  return activeMode == MODE_SPRAY &&
         valveState == VALVE_IDLE &&
         !waterLevelLow() &&
         trip == TRIP_NONE;
}
void startValveMovement(Mode m) {

  if (valveState == VALVE_MOVING) return;

  valveTargetMode = m;

  setValvePosition(m);

  valveMoveStarted = millis();

  valveState = VALVE_MOVING;

  // Never allow spraying during valve movement.
  sprayActive = false;

  setPump(false);
}

// Called continuously from loop().

void updateValveMovement() {


  if (millis() - valveMoveStarted >= VALVE_TRAVEL_TIME) {

    // Hold the position: spray keeps both relays ON, other modes keep them OFF.
    setValvePosition(valveTargetMode);

    valveState = VALVE_IDLE;
    activeMode = valveTargetMode;
  }
}

void tripValveAction() {

  // All safety trips stop the pump.
  sprayActive = false;
  setPump(false);

  // All safety trips enter standby.
  requestedMode = MODE_STANDBY;

  // Request safe valve movement.
  if (valveState != VALVE_MOVING) {
    startValveMovement(requestedMode);
  }
}

float readPumpTempC() {
  // Optional sensor hook. Return NAN until the actual sensor conversion is added.
  return NAN;
}


// =====================================================
// 4. BATTERY, PRESSURE AND WATER LEVEL
// =====================================================
float batteryPercent(float v) {
  if (v >= CHART[0].v) return 100.0f;
  if (v <= CHART[CHART_N - 1].v) return 0.0f;
  for (int i = 0; i < CHART_N - 1; i++) {
    if (v <= CHART[i].v && v >= CHART[i + 1].v) {
      return CHART[i + 1].pct + (CHART[i].pct - CHART[i + 1].pct) *
             (v - CHART[i + 1].v) / (CHART[i].v - CHART[i + 1].v);
    }
  }
  return 0.0f;
}

void readBattery() {
  uint32_t sum = 0;
  for (int i = 0; i < 20; i++) sum += analogReadMilliVolts(PIN_BATTERY);
  batteryV   = (sum / 20.0f) / 1000.0f * BATT_DIVIDER * BATT_CAL;
  batteryPct = batteryPercent(batteryV);
}

// Fresh reading taken only while the pump is OFF, right before it would start.
bool batteryOkToStartPump() {
  readBattery();
  if (batteryPct <= BATTERY_STANDBY_PCT) {
    batteryBlocked = true;
    return false;
  }
  return true;
}

void readPressure() {
  static bool ready = false;

  uint32_t samples[9];

  // Collect 9 ADC voltage samples
  for (int i = 0; i < 9; i++) {
    samples[i] = analogReadMilliVolts(PIN_PRESSURE);
    delayMicroseconds(1000);
  }

  // Sort samples
  for (int i = 0; i < 8; i++) {
    for (int j = i + 1; j < 9; j++) {
      if (samples[j] < samples[i]) {
        uint32_t temp = samples[i];
        samples[i] = samples[j];
        samples[j] = temp;
      }
    }
  }

  // Median of 9 samples
  float adcVoltage = samples[4] / 1000.0f;

  // Convert divider voltage to sensor voltage
  pressureSensorV = adcVoltage * P_DIVIDER;

  // Convert voltage to PSI
  float raw = (P_FULL / (P_V1 - P_V0)) *
              (pressureSensorV - P_V0);

  raw = constrain(raw, 0.0f, P_FULL);

  // EMA filtering
  pressurePsi = ready
    ? pressurePsi + P_ALPHA * (raw - pressurePsi)
    : raw;

  ready = true;
}

struct Debounce {
  bool state = false, cand = false, init = false;
  uint32_t since = 0;
  void update(bool raw) {
    uint32_t now = millis();
    if (!init) { state = cand = raw; since = now; init = true; return; }
    if (raw != cand) { cand = raw; since = now; }
    if (now - since >= LEVEL_DEBOUNCE_MS) state = cand;
  }
};
Debounce lowWet, highWet;

void readLevels() {
  lowWet.update(digitalRead(PIN_LEVEL_LOW));
  highWet.update(digitalRead(PIN_LEVEL_HIGH));
}
bool waterLevelLow() { return !lowWet.state; }
bool levelSensorFault() { return highWet.state && !lowWet.state; }
const char* waterState() {
  if (!HAVE_LEVEL_SENSOR) return "n/a";
  if (levelSensorFault()) return "fault";
  if (highWet.state) return "full";
  return lowWet.state ? "ok" : "low";
}

// =====================================================
// 5. SPEED AND FLOW
// =====================================================
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t windowPulses = 0;
volatile uint32_t lastEdgeUs   = 0;
volatile int      lastLevel    = HIGH;

void IRAM_ATTR tachISR() {
  uint32_t now = micros();
  if (now - lastEdgeUs < TACH_DEBOUNCE_US) return;
  lastEdgeUs = now;
  int level = digitalRead(PIN_TACH);
  if (level == LOW && lastLevel == HIGH) {
  windowPulses++;
  lastPulseMs = millis();
}  
  lastLevel = level;
}

void updateSpeed() {
  if (USE_FIXED_SPEED) {
    static uint32_t lastMs = 0;
    uint32_t now = millis();

    speedMps = FIXED_SPEED_MPS;
    speedRpm = 0;
    speedPulseCount = 0;

    if (sprayActive && lastMs != 0) {
      distanceM += speedMps * (now - lastMs) / 1000.0f;
    }

    lastMs = now;
    return;
  }

  static uint32_t lastWindowMs = 0;
  static uint32_t totalPulses  = 0;
  static float emaRpm = 0;
  static bool emaInit = false, started = false;

  uint32_t now = millis();

  if (!started) {
    lastWindowMs = now;
    started = true;
    return;
  }

  uint32_t elapsed = now - lastWindowMs;
  if (elapsed < SPEED_WINDOW_MS) return;

  lastWindowMs = now;

  uint32_t count;

  portENTER_CRITICAL(&mux);
  count = windowPulses;
  windowPulses = 0;
  portEXIT_CRITICAL(&mux);

  // Save values for printing elsewhere in loop()
  speedPulseCount = count;

  totalPulses += count;
  distanceM = totalPulses * WHEEL_CIRC_M / PULSES_PER_REV;

  float rpm = (count * 60000.0f) /
              (PULSES_PER_REV * (float)elapsed);

  if (count == 0) {
    emaRpm = 0;
    emaInit = false;
  } else if (!emaInit) {
    emaRpm = rpm;
    emaInit = true;
  } else {
    emaRpm = SPEED_ALPHA * rpm +
             (1.0f - SPEED_ALPHA) * emaRpm;
  }

  speedRpm = emaRpm;
  speedMps = (emaRpm / 60.0f) * WHEEL_CIRC_M;
}

pcnt_unit_handle_t flowUnit = NULL;
uint32_t lastFlowMs = 0;
uint64_t flowPulses = 0;

void checkSpeedStall() {
  if (USE_FIXED_SPEED) return;

  static bool wasArmed = false;
  bool armed = modeAllowsSpray();

  if (!armed) { wasArmed = false; return; }

  uint32_t now = millis();

  // First cycle of spray: start the 6 s window from now.
  if (!wasArmed) {
    wasArmed = true;
    lastPulseMs = now;
    return;
  }

  if (now - lastPulseMs >= SPEED_STALL_TIMEOUT_MS) {
    speedMps = 0.0f;
    speedRpm = 0.0f;
    sprayActive = false;
    setPump(false);
    requestedMode = MODE_STANDBY;   
    pendingStallEvent = true;
    wasArmed = false;
  }
}


void flowInit() {
  pinMode(PIN_FLOW, INPUT_PULLUP);
  pcnt_unit_config_t u = {};
  u.low_limit = -1; u.high_limit = 30000;
  ESP_ERROR_CHECK(pcnt_new_unit(&u, &flowUnit));
  pcnt_chan_config_t c = {};
  c.edge_gpio_num = PIN_FLOW; c.level_gpio_num = -1;
  pcnt_channel_handle_t ch = NULL;
  ESP_ERROR_CHECK(pcnt_new_channel(flowUnit, &c, &ch));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD));
  pcnt_glitch_filter_config_t f = {};
  f.max_glitch_ns = 1000;
  ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(flowUnit, &f));
  ESP_ERROR_CHECK(pcnt_unit_enable(flowUnit));
  ESP_ERROR_CHECK(pcnt_unit_clear_count(flowUnit));
  ESP_ERROR_CHECK(pcnt_unit_start(flowUnit));
}

// =====================================================
// 6. CONTROL AND TRIPS
// =====================================================
void setPump(bool on) {
  if (on == pumpOn) return;
  pumpOn = on;
  lastPumpChange = millis();
  digitalWrite(PIN_PUMP, (on != RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

void updateReferenceControl() {
  float rate = setpointLpm; // R, L/m²
  sprayActive = (trip == TRIP_NONE) && rate > 0.0f &&
                speedMps >= MIN_SPEED_MPS && modeAllowsSpray();

  if (!sprayActive) {
    targetFlowLpm = 0.0f;
    pressureTargetPsi = 0.0f;
    flowLimited = false;
    return;
  }

  // Q_target = R × v × W × 60.
  float requestedFlow = rate * speedMps * APPLICATION_WIDTH_M * 60.0f;
  // Keep the mathematical Q_target unchanged. MAX_FLOW_LPM is used only as
  // a diagnostic/safety indication below, not to alter the reference model.
  targetFlowLpm = requestedFlow;

  // P_target = P_ref × (Q_target / Q_ref)^2.
  // P_MIN/P_MAX are safety bounds; measured pressure remains the PV.
  if (REFERENCE_FLOW_LPM > 0.0f) {
    float calculatedPressure = REFERENCE_PRESSURE_PSI *
                               powf(targetFlowLpm / REFERENCE_FLOW_LPM, 2.0f);
    pressureTargetPsi = constrain(calculatedPressure, P_MIN, P_MAX);
  } else {
    pressureTargetPsi = 0.0f;
  }

  // Diagnostic only: flow is no longer used to control the pump pressure.
  bool flowCapped = requestedFlow > MAX_FLOW_LPM;
  bool pressureCapped = pressureTargetPsi >= P_MAX &&
                        flowLpm < 0.9f * targetFlowLpm;
  flowLimited = flowCapped || pressureCapped;
}

void updateFlow() {
  uint32_t now = millis();
  uint32_t dt = now - lastFlowMs;
  if (dt < 1000) return;
  lastFlowMs = now;
  int cnt = 0;
  ESP_ERROR_CHECK(pcnt_unit_get_count(flowUnit, &cnt));
  ESP_ERROR_CHECK(pcnt_unit_clear_count(flowUnit));
  flowPulses += cnt;
  flowLpm = cnt * 60000.0f / (PULSES_PER_LITRE * dt);
  litresTotal = flowPulses / PULSES_PER_LITRE;
}

void updateCirculatePump() {
  // Left circulate or valve moving: forget the old cycle.
  if (activeMode != MODE_CIRCULATE || valveState != VALVE_IDLE) {
    circulatePumpActive = false;
    circulatePumpFinished = false;
    circulateRestartRequest = false;
    setPump(false);
    return;
  }

  if (trip != TRIP_NONE) {
    circulatePumpActive = false;
    circulateRestartRequest = false;
    setPump(false);
    return;
  }

  // A press only counts if the previous cycle has finished.
  if (circulateRestartRequest) {
    circulateRestartRequest = false;
    if (circulatePumpFinished) circulatePumpFinished = false;
  }

  if (circulatePumpFinished) { setPump(false); return; }

  if (!circulatePumpActive) {
    if (!batteryOkToStartPump()) return;   // trip is raised next cycle
    circulatePumpActive = true;
    circulatePumpStarted = millis();
    setPump(true);
    return;
  }

  if (millis() - circulatePumpStarted >= CIRCULATE_PUMP_TIME_MS) {
    setPump(false);
    circulatePumpActive = false;
    circulatePumpFinished = true;
  }
}

void controlPump() {
  if (activeMode == MODE_CIRCULATE) { updateCirculatePump(); return; }

  if (!sprayActive) {
    setPump(false);
    circulatePumpActive = false;
    return;
  }

  bool want = pumpOn;
  if (pressurePsi < pressureTargetPsi - HYST)      want = true;
  else if (pressurePsi > pressureTargetPsi + HYST) want = false;

  if (want != pumpOn && millis() - lastPumpChange >= PUMP_MIN_DWELL_MS) {
    if (want && !batteryOkToStartPump()) return;   // trip is raised next cycle
    setPump(want);
  }
}

Trip checkTrips() {

  // Pressure sensor and wiring safety checks remain immediate.
  if (pressureSensorV < SENSOR_V_MIN ||
      pressureSensorV > SENSOR_V_MAX)
    return TRIP_SENSOR_FAULT;

  if (pressurePsi > REGULATOR_PSI)
    return TRIP_OVERPRESSURE;

  if (HAVE_TEMP_SENSOR &&
      !isnan(pumpTempC) &&
      pumpTempC > PUMP_TEMP_MAX_C)
    return TRIP_PUMP_TEMP;

  if (HAVE_LEVEL_SENSOR && levelSensorFault())
    return TRIP_SENSOR_FAULT;

  if (HAVE_LEVEL_SENSOR && waterLevelLow())
    return TRIP_WATER_LOW;

  // Battery: batteryBlocked is set by batteryOkToStartPump() when a rested,
  // pump-off reading is at or below BATTERY_STANDBY_PCT. The trip then holds
  // until the battery recovers to BATTERY_RESUME_PCT (hysteresis).
  if (trip == TRIP_BATTERY_LOW || batteryBlocked) {
    if (batteryPct < BATTERY_RESUME_PCT) return TRIP_BATTERY_LOW;
    batteryBlocked = false;
  }

  return TRIP_NONE;
}

void handleTrips() {
  Trip t = checkTrips();
  if (t == TRIP_NONE) {
    trip = TRIP_NONE;
    return;
  }

  // Trips are not latched. Perform the action and publish only when a new
  // trip becomes active; it clears automatically when the condition clears.
  if (t != trip) {
    trip = t;
    sprayActive = false;
    setPump(false);
    tripValveAction();
    pendingTripEvent = t;
  }
}

void syncMode() {

  if (trip != TRIP_NONE) return;

  Mode m = requestedMode;

  if (m == activeMode && valveState == VALVE_IDLE)
    return;

  if (valveState == VALVE_MOVING)
    return;

if (m != activeMode) {

  circulatePumpActive = false;

  startValveMovement(m);
}
}

// =====================================================
// 7. NETWORK
// =====================================================
WiFiClientSecure secureClient;
PubSubClient mqtt(secureClient);
String num(float v, int d) { return isnan(v) ? String("null") : String(v, d); }

void publishTelemetry() {
  float applied = (speedMps >= MIN_SPEED_MPS && APPLICATION_WIDTH_M > 0.0f)
                    ? flowLpm / (speedMps * APPLICATION_WIDTH_M * 60.0f) : 0.0f;
  String j;
  j.reserve(640);
  j  = "{\"pressure\":" + num(pressurePsi, 1);
  j += ",\"pressure_target\":" + num(pressureTargetPsi, 1);
  j += ",\"battery_v\":" + num(batteryV, 2);
  j += ",\"battery_pct\":" + num(batteryPct, 0);
  j += ",\"speed_mps\":" + num(speedMps, 2);
  j += ",\"flow_lpm\":" + num(flowLpm, 1);
  j += ",\"flow_target_lpm\":" + num(targetFlowLpm, 1);
  j += ",\"setpoint_l_per_m2\":" + num(setpointLpm, 2);
  j += ",\"reference_pressure_psi\":" + num(REFERENCE_PRESSURE_PSI, 1);
  j += ",\"reference_flow_lpm\":" + num(REFERENCE_FLOW_LPM, 1);
  j += ",\"applied_l_per_m2\":" + num(applied, 2);
  j += ",\"litres\":" + num(litresTotal, 1);
  j += ",\"distance_m\":" + num(distanceM, 1);
  j += ",\"temp_c\":" + num(pumpTempC, 1);
  j += ",\"water_state\":\"" + String(waterState()) + "\"";
  j += ",\"pump\":" + String(pumpOn ? 1 : 0);
  j += ",\"spray\":" + String(sprayActive ? 1 : 0);
  j += ",\"flow_limited\":" + String(flowLimited ? 1 : 0);
  j += ",\"mode\":\"" + String(MODE_NAMES[activeMode]) + "\"";
  j += ",\"trip\":\"" + String(TRIP_NAMES[trip]) + "\"}";
  mqtt.publish((PREFIX + "/telemetry").c_str(), j.c_str());
}

void publishTripEvent(Trip t) {
  String j = "{\"event\":\"trip\",\"trip\":\"" + String(TRIP_NAMES[t]) + "\"";
  if (t == TRIP_OVERPRESSURE) j += ",\"message\":\"Overpressure: system moved to standby mode\"";
  else if (t == TRIP_WATER_LOW) j += ",\"message\":\"Low water: system placed in standby mode\",\"water_state\":\"" + String(waterState()) + "\"";
  else if (t == TRIP_BATTERY_LOW) j += ",\"message\":\"Battery at or below 20 percent: system placed in standby\"";
  j += "}";
   mqtt.publish((PREFIX + "/event").c_str(), j.c_str());
}

// Commands: <PREFIX>/cmd/setpoint (L per metre), standby, circulate, fill, reset
void onMessage(char* topic, byte* payload, unsigned int len) {
  char msg[24];
  if (len > 23) len = 23;
  memcpy(msg, payload, len); msg[len] = 0;
  const char* cmd = strrchr(topic, '/');
  if (!cmd) return;
  cmd++;

  // Mode commands are boolean commands: payload 1 executes the command,
  // payload 0 is ignored. Setpoint remains a numeric command below.
  bool commandOn = !strcmp(msg, "1");

if (!strcmp(cmd, "setpoint")) {
  float s = atof(msg);

  setpointLpm = constrain(
    s,
    0.0f,
    MAX_APPLICATION_RATE_L_PER_M2
  );

  if (setpointLpm > 0.0f &&
      !waterLevelLow() &&
      trip == TRIP_NONE) {
    requestedMode = MODE_SPRAY;
  } else if (setpointLpm <= 0.0f &&
             requestedMode == MODE_SPRAY) {
    requestedMode = MODE_STANDBY;
  }

} else if (!strcmp(cmd, "standby") && commandOn) {

  requestedMode = MODE_STANDBY;

} else if (!strcmp(cmd, "circulate") && commandOn) {
  circulateRestartRequest = true;   // ignored unless the 1 min cycle has finished
  requestedMode = MODE_CIRCULATE;

} else if (!strcmp(cmd, "fill") && commandOn) {

  requestedMode = MODE_FILL;

} else if (!strcmp(cmd, "reset")) {

  // Trips clear according to the safety logic.
}

}

void netTask(void*) {
  uint32_t lastTry = 0, lastPub = 0;
  bool timeStarted = false;
  for (;;) {
    if (WiFi.status() == WL_CONNECTED) {
      if (!timeStarted) { configTime(0, 0, "pool.ntp.org", "time.google.com"); timeStarted = true; }
      if (!mqtt.connected()) {
        if (time(nullptr) > 1700000000 && millis() - lastTry > 5000) {
          lastTry = millis();
          String id = "irrig-" + String((uint32_t)ESP.getEfuseMac(), HEX);
          if (mqtt.connect(id.c_str(), MQTT_USER, MQTT_PASS)) mqtt.subscribe((PREFIX + "/cmd/#").c_str());
        }
      } else {
        mqtt.loop();
        if (pendingTripEvent != TRIP_NONE) {
          Trip eventTrip = pendingTripEvent;
          pendingTripEvent = TRIP_NONE;
          publishTripEvent(eventTrip);
        }
        if (pendingStallEvent) {
          pendingStallEvent = false;
          mqtt.publish((PREFIX + "/event").c_str(),
          "{\"event\":\"speed_timeout\",\"message\":\"No speed pulses for 6 s: system placed in standby\"}");
        }
        if (millis() - lastPub >= 2000) { lastPub = millis(); publishTelemetry(); }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// =====================================================
// 8. SETUP AND LOOP
// =====================================================
void setup() {
  pinMode(PIN_PUMP, OUTPUT);
  pinMode(VALVE_RELAY1, OUTPUT);
  pinMode(VALVE_RELAY2, OUTPUT);
  valveMotorOff(); 
  digitalWrite(PIN_PUMP, RELAY_ACTIVE_LOW ? HIGH : LOW);
  pinMode(PIN_LEVEL_LOW, LEVEL_INPUT_MODE);
  pinMode(PIN_LEVEL_HIGH, LEVEL_INPUT_MODE);
  Serial.begin(115200);
  Serial.printf("Reset reason code: %d\n", (int)esp_reset_reason());

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BATTERY, ADC_11db);
  analogSetPinAttenuation(PIN_PRESSURE, ADC_11db);

  pinMode(PIN_TACH, TACH_INPUT_MODE);
  if (!USE_FIXED_SPEED) {
    lastLevel = digitalRead(PIN_TACH);
    attachInterrupt(digitalPinToInterrupt(PIN_TACH), tachISR, CHANGE);
  }
  flowInit();
  readPressure();
  readBattery();
  readLevels();
  lastFlowMs = millis();

  if (P_MAX + HYST >= REGULATOR_PSI) Serial.println("WARNING: P_MAX + HYST reaches the regulator cap");
  if (!HAVE_TEMP_SENSOR) Serial.println("INFO: pump temperature sensor is not fitted; temperature trip is disabled");
  if (!HAVE_LEVEL_SENSOR) Serial.println("WARNING: water level trip is disabled");

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  secureClient.setCACert(CA_CERT);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMessage);
  mqtt.setBufferSize(768);
  xTaskCreatePinnedToCore(netTask, "net", 12288, NULL, 1, NULL, 0);
}

void loop() {

  static uint32_t lastFast = 0;
  static uint32_t lastSlow = 0;

  uint32_t now = millis();

  // Service valve movement continuously.
  updateValveMovement();

  if (now - lastFast >= 100) {

    lastFast = now;

    readPressure();
    readLevels();

    if (HAVE_TEMP_SENSOR)
      pumpTempC = readPumpTempC();

    updateSpeed();

    // Check safety conditions first.
    handleTrips();

    checkSpeedStall();

    // Synchronize requested operating mode.
    syncMode();

    // Calculate spray demand after mode synchronization.
    updateReferenceControl();

    // Operate pump only when permitted.
    controlPump();
  }

  if (now - lastSlow >= 1000) {

    lastSlow = now;

    readBattery();
  }

  updateFlow();

  static uint32_t lastDbg = 0;
  if (millis() - lastDbg >= 1000) {
    lastDbg = millis();
    Serial.printf("act=%s req=%s valve=%d trip=%s spray=%d pump=%d P=%.1f Pt=%.1f V=%.2f\n",
      MODE_NAMES[activeMode], MODE_NAMES[requestedMode], (int)valveState,
      TRIP_NAMES[trip], sprayActive, pumpOn, pressurePsi, pressureTargetPsi, batteryV);

    Serial.printf("sincePulse=%lu ms  armed=%d  req=%s\n",
      (unsigned long)(millis() - lastPulseMs),
      (int)modeAllowsSpray(),
      MODE_NAMES[requestedMode]);

    Serial.print("Pulses: ");
    Serial.print(speedPulseCount);
    Serial.print(" || RPM: ");
    Serial.print(speedRpm, 2);
    Serial.print(" || Speed: ");
    Serial.print(speedMps, 2);
    Serial.println(" m/s");
  }
}