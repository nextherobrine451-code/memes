// Author: Jieheng Cao with contributions from Adam Oubtrou
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

WebServer server(80);

constexpr uint8_t INTERSECTION_ID = 1;

#if !__has_include("secrets.h")
#error "secrets.h not found: copy secrets.h (or secrets.h.example, filled in) into this sketch's folder"
#endif
#include "secrets.h"

constexpr uint8_t NS_RED_PIN = 13;
constexpr uint8_t NS_YELLOW_PIN = 14;
constexpr uint8_t NS_GREEN_PIN = 16;

constexpr uint8_t EW_RED_PIN = 17;
constexpr uint8_t EW_YELLOW_PIN = 18;
constexpr uint8_t EW_GREEN_PIN = 19;

constexpr uint8_t MOTOR_STBY_PIN = 23;

constexpr uint8_t NUM_LANES = 4;
enum LaneIdx : uint8_t { LANE_N = 0, LANE_S = 1, LANE_E = 2, LANE_W = 3 };

// Types used in function signatures must be declared before the first function,
// otherwise the Arduino auto-prototype step fails with "does not name a type".
enum class BeltMode : uint8_t {
  FOLLOW_LIGHTS = 0,
  ALWAYS_RUN = 1,
  ALWAYS_STOP = 2
};

struct LaneSettings {
  uint8_t speed;
  uint8_t minPower;
  BeltMode mode;
  bool reverse;
  bool brake;
};

struct BeltSettings {
  LaneSettings lane[NUM_LANES];
  uint8_t yellowPct;
  uint16_t rampTenths;
};

struct LanePins {
  char letter;
  bool nsGroup;
  uint8_t pwm;
  uint8_t in1;
  uint8_t in2;
  uint8_t channel;
};

constexpr LanePins LANE_PINS[NUM_LANES] = {
  {'n', true,  25, 26, 27, 0},
  {'s', true,   4, 21,  5, 1},
  {'e', false, 32, 33, 22, 2},
  {'w', false, 15,  2, 12, 3},
};

constexpr uint16_t DEFAULT_NS_GREEN_SECONDS = 38;
constexpr uint16_t DEFAULT_EW_GREEN_SECONDS = 28;
constexpr uint16_t DEFAULT_YELLOW_SECONDS = 4;
constexpr uint16_t ALL_RED_SECONDS = 2;

constexpr uint16_t MIN_GREEN_SECONDS = 10;
constexpr uint16_t MAX_GREEN_SECONDS = 90;

constexpr uint16_t MIN_YELLOW_SECONDS = 1;
constexpr uint16_t MAX_YELLOW_SECONDS = 5;

constexpr unsigned long COMMUNICATION_TIMEOUT_MS = 360000;

constexpr unsigned long WIFI_RECONNECT_INTERVAL_MS = 5000;

constexpr unsigned long STATUS_PRINT_INTERVAL_MS = 5000;

enum class TrafficState {
  NS_GREEN,
  NS_YELLOW,
  ALL_RED_BEFORE_EW,
  EW_GREEN,
  EW_YELLOW,
  ALL_RED_BEFORE_NS
};

struct TimingCommand {
  uint8_t intersectionId;
  uint16_t nsGreenSeconds;
  uint16_t ewGreenSeconds;
  unsigned long sequenceNumber;
};

TrafficState currentState = TrafficState::NS_GREEN;

unsigned long stateStartTimeMs = 0;
unsigned long lastValidCommandMs = 0;
unsigned long lastSequenceNumber = 0;

unsigned long lastWiFiReconnectAttemptMs = 0;
unsigned long lastStatusPrintMs = 0;

unsigned long nsGreenTimeMs =
    DEFAULT_NS_GREEN_SECONDS * 1000UL;

unsigned long ewGreenTimeMs =
    DEFAULT_EW_GREEN_SECONDS * 1000UL;

unsigned long yellowTimeMs =
    DEFAULT_YELLOW_SECONDS * 1000UL;

unsigned long pendingNsGreenTimeMs = 0;
unsigned long pendingEwGreenTimeMs = 0;

bool newTimingPending = false;
bool fallbackMode = true;
bool previousWiFiConnected = false;
bool wifiWasLost = false;

String lastEvent = "";
unsigned long lastEventMs = 0;

void noteEvent(const char* msg) {
  lastEvent = msg;
  lastEventMs = millis();
}

String serialBuffer;

constexpr uint32_t MOTOR_PWM_HZ = 20000;
constexpr uint8_t MOTOR_PWM_BITS = 10;
constexpr uint32_t MOTOR_PWM_MAX = (1UL << MOTOR_PWM_BITS) - 1;
constexpr unsigned long MOTOR_UPDATE_MS = 20;
constexpr unsigned long BELT_TEST_MAX_S = 10;
constexpr unsigned long BELT_SAVE_DELAY_MS = 1500;

BeltSettings belt = {
  {
    {50, 0, BeltMode::FOLLOW_LIGHTS, false, true},
    {50, 0, BeltMode::FOLLOW_LIGHTS, false, true},
    {50, 0, BeltMode::FOLLOW_LIGHTS, false, true},
    {50, 0, BeltMode::FOLLOW_LIGHTS, false, true},
  },
  40, 5
};

float laneNowPct[NUM_LANES] = {0, 0, 0, 0};
bool beltEstop = false;
bool beltTestActive = false;
unsigned long beltTestStartMs = 0;
unsigned long beltTestMs = 0;
uint8_t beltTestFirst = 0;
uint8_t beltTestCount = NUM_LANES;
unsigned long lastMotorUpdateMs = 0;
bool beltSavePending = false;
unsigned long beltSaveDueMs = 0;

Preferences beltPrefs;

void motorPwmAttach(uint8_t pin, uint8_t channel) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcAttach(pin, MOTOR_PWM_HZ, MOTOR_PWM_BITS);
#else
  ledcSetup(channel, MOTOR_PWM_HZ, MOTOR_PWM_BITS);
  ledcAttachPin(pin, channel);
#endif
}

void motorPwmWrite(uint8_t pin, uint8_t channel, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

BeltMode beltModeFromInt(long v) {
  if (v == 1) return BeltMode::ALWAYS_RUN;
  if (v == 2) return BeltMode::ALWAYS_STOP;
  return BeltMode::FOLLOW_LIGHTS;
}

const char* beltModeName(BeltMode m) {
  switch (m) {
    case BeltMode::ALWAYS_RUN: return "run";
    case BeltMode::ALWAYS_STOP: return "hold";
    default: return "follow";
  }
}

uint8_t clampU8(long v, long lo, long hi) {
  if (v < lo) v = lo;
  if (v > hi) v = hi;
  return static_cast<uint8_t>(v);
}

bool laneSettingsEqual(const LaneSettings& a, const LaneSettings& b) {
  return a.speed == b.speed && a.minPower == b.minPower && a.mode == b.mode &&
         a.reverse == b.reverse && a.brake == b.brake;
}

String prefKey(const char* base, uint8_t lane) {
  return String(base) + String(lane);
}

void loadBeltSettings() {
  beltPrefs.begin("belt", true);
  belt.yellowPct = clampU8(beltPrefs.getUChar("yel", belt.yellowPct), 0, 100);
  belt.rampTenths = clampU8(beltPrefs.getUChar("ramp", belt.rampTenths), 0, 100);
  for (uint8_t i = 0; i < NUM_LANES; i++) {
    LaneSettings& L = belt.lane[i];

    const bool ns = LANE_PINS[i].nsGroup;
    const uint8_t oldSpeed = beltPrefs.getUChar(ns ? "ns" : "ew", L.speed);
    const uint8_t oldMode = beltPrefs.getUChar(ns ? "mns" : "mew", 0);
    const bool oldRev = beltPrefs.getBool(ns ? "rns" : "rew", L.reverse);
    const uint8_t oldMinP = beltPrefs.getUChar("minp", L.minPower);
    const bool oldBrake = beltPrefs.getBool("brk", L.brake);
    L.speed = clampU8(beltPrefs.getUChar(prefKey("sp", i).c_str(), oldSpeed), 0, 100);
    L.minPower = clampU8(beltPrefs.getUChar(prefKey("mp", i).c_str(), oldMinP), 0, 60);
    L.mode = beltModeFromInt(beltPrefs.getUChar(prefKey("md", i).c_str(), oldMode));
    L.reverse = beltPrefs.getBool(prefKey("rv", i).c_str(), oldRev);
    L.brake = beltPrefs.getBool(prefKey("bk", i).c_str(), oldBrake);
  }
  beltPrefs.end();
}

void saveBeltSettings() {
  beltPrefs.begin("belt", false);
  beltPrefs.putUChar("yel", belt.yellowPct);
  beltPrefs.putUChar("ramp", static_cast<uint8_t>(belt.rampTenths));
  for (uint8_t i = 0; i < NUM_LANES; i++) {
    const LaneSettings& L = belt.lane[i];
    beltPrefs.putUChar(prefKey("sp", i).c_str(), L.speed);
    beltPrefs.putUChar(prefKey("mp", i).c_str(), L.minPower);
    beltPrefs.putUChar(prefKey("md", i).c_str(), static_cast<uint8_t>(L.mode));
    beltPrefs.putBool(prefKey("rv", i).c_str(), L.reverse);
    beltPrefs.putBool(prefKey("bk", i).c_str(), L.brake);
  }
  beltPrefs.end();
}

void driveMotor(uint8_t lane, float pct, bool forceBrake) {
  const LanePins& P = LANE_PINS[lane];
  const LaneSettings& L = belt.lane[lane];

  if (pct < 0.5f) {
    const uint8_t level = (forceBrake || L.brake) ? HIGH : LOW;
    digitalWrite(P.in1, level);
    digitalWrite(P.in2, level);
    motorPwmWrite(P.pwm, P.channel, 0);
    return;
  }

  const float power = L.minPower + (100.0f - L.minPower) * pct / 100.0f;
  uint32_t duty = static_cast<uint32_t>(power / 100.0f * MOTOR_PWM_MAX + 0.5f);
  if (duty > MOTOR_PWM_MAX) duty = MOTOR_PWM_MAX;
  digitalWrite(P.in1, L.reverse ? LOW : HIGH);
  digitalWrite(P.in2, L.reverse ? HIGH : LOW);
  motorPwmWrite(P.pwm, P.channel, duty);
}

void beginBelts() {
  pinMode(MOTOR_STBY_PIN, OUTPUT);
  digitalWrite(MOTOR_STBY_PIN, LOW);
  for (uint8_t i = 0; i < NUM_LANES; i++) {
    pinMode(LANE_PINS[i].in1, OUTPUT);
    pinMode(LANE_PINS[i].in2, OUTPUT);
    motorPwmAttach(LANE_PINS[i].pwm, LANE_PINS[i].channel);
  }

  loadBeltSettings();
  for (uint8_t i = 0; i < NUM_LANES; i++) driveMotor(i, 0, true);
  digitalWrite(MOTOR_STBY_PIN, HIGH);

  Serial.print("Belts ready:");
  for (uint8_t i = 0; i < NUM_LANES; i++) {
    Serial.print(" ");
    Serial.print(static_cast<char>(LANE_PINS[i].letter - 32));
    Serial.print(" ");
    Serial.print(belt.lane[i].speed);
    Serial.print("%");
  }
  Serial.println();
}

float beltTargetPct(uint8_t lane) {
  if (beltEstop) return 0;

  const LaneSettings& L = belt.lane[lane];
  const float speed = L.speed;

  if (beltTestActive) {
    const unsigned long idx = (millis() - beltTestStartMs) / beltTestMs;
    return (idx < beltTestCount && lane == beltTestFirst + idx) ? speed : 0;
  }

  if (L.mode == BeltMode::ALWAYS_STOP) return 0;
  if (L.mode == BeltMode::ALWAYS_RUN) return speed;

  const bool ns = LANE_PINS[lane].nsGroup;
  const float creep = speed * belt.yellowPct / 100.0f;
  switch (currentState) {
    case TrafficState::NS_GREEN: return ns ? speed : 0;
    case TrafficState::NS_YELLOW: return ns ? creep : 0;
    case TrafficState::EW_GREEN: return ns ? 0 : speed;
    case TrafficState::EW_YELLOW: return ns ? 0 : creep;
    default: return 0;
  }
}

float rampToward(float current, float target, float maxStep) {
  if (target > current + maxStep) return current + maxStep;
  if (target < current - maxStep) return current - maxStep;
  return target;
}

void updateBelts() {
  const unsigned long now = millis();
  if (now - lastMotorUpdateMs < MOTOR_UPDATE_MS) return;
  const float dt = (now - lastMotorUpdateMs) / 1000.0f;
  lastMotorUpdateMs = now;

  if (beltTestActive && (now - beltTestStartMs) >= beltTestCount * beltTestMs) {
    beltTestActive = false;
  }

  float maxStep = 100.0f;
  if (belt.rampTenths > 0) {
    maxStep = (100.0f / (belt.rampTenths / 10.0f)) * dt;
  }
  for (uint8_t i = 0; i < NUM_LANES; i++) {
    laneNowPct[i] = rampToward(laneNowPct[i], beltTargetPct(i), maxStep);
    driveMotor(i, laneNowPct[i], beltEstop);
  }

  if (beltSavePending && now >= beltSaveDueMs) {
    beltSavePending = false;
    saveBeltSettings();
  }
}

String beltJson() {
  String j = "{\"yellow\":" + String(belt.yellowPct);
  j += ",\"ramp\":" + String(belt.rampTenths / 10.0, 1);
  for (uint8_t i = 0; i < NUM_LANES; i++) {
    const char c = LANE_PINS[i].letter;
    const LaneSettings& L = belt.lane[i];
    j += String(",\"speed_") + c + "\":" + String(L.speed);
    j += String(",\"min_power_") + c + "\":" + String(L.minPower);
    j += String(",\"mode_") + c + "\":\"" + beltModeName(L.mode) + "\"";
    j += String(",\"rev_") + c + "\":" + (L.reverse ? "true" : "false");
    j += String(",\"brake_") + c + "\":" + (L.brake ? "true" : "false");
    j += String(",\"now_") + c + "\":" + String(laneNowPct[i], 0);
  }
  j += String(",\"estop\":") + (beltEstop ? "true" : "false");
  j += String(",\"test\":") + (beltTestActive ? "true" : "false") + "}";
  return j;
}

int readIntArg(const String& name, long lo, long hi, long& out) {
  if (!server.hasArg(name)) return 0;
  String v = server.arg(name);
  v.trim();
  if (v.length() == 0 || v.length() > 6) return -1;
  for (unsigned int i = 0; i < v.length(); i++) {
    const char c = v[i];
    if (!(c >= '0' && c <= '9') && !(i == 0 && c == '-')) return -1;
  }
  const long x = v.toInt();
  if (x < lo || x > hi) return -1;
  out = x;
  return 1;
}

int readModeArg(const String& name, BeltMode& out) {
  if (!server.hasArg(name)) return 0;
  String v = server.arg(name);
  v.trim();
  if (v == "follow") out = BeltMode::FOLLOW_LIGHTS;
  else if (v == "run") out = BeltMode::ALWAYS_RUN;
  else if (v == "hold") out = BeltMode::ALWAYS_STOP;
  else return -1;
  return 1;
}

void readLaneArgs(const String& suffix, LaneSettings& L, String& badName) {
  long v = 0;
  int r;
  String n;

  n = "speed_" + suffix;
  r = readIntArg(n, 0, 100, v);
  if (r < 0) badName = n; else if (r > 0) L.speed = v;

  n = "min_power_" + suffix;
  r = readIntArg(n, 0, 60, v);
  if (r < 0) badName = n; else if (r > 0) L.minPower = v;

  n = "rev_" + suffix;
  r = readIntArg(n, 0, 1, v);
  if (r < 0) badName = n; else if (r > 0) L.reverse = (v == 1);

  n = "brake_" + suffix;
  r = readIntArg(n, 0, 1, v);
  if (r < 0) badName = n; else if (r > 0) L.brake = (v == 1);

  n = "mode_" + suffix;
  r = readModeArg(n, L.mode);
  if (r < 0) badName = n;
}

void handleMotor() {
  BeltSettings next = belt;
  String badName;
  long v = 0;
  int r;

  for (uint8_t i = 0; i < NUM_LANES; i++) {
    readLaneArgs(String(LANE_PINS[i].letter), next.lane[i], badName);
  }

  const char* axis[2] = {"ns", "ew"};
  for (uint8_t a = 0; a < 2; a++) {
    const bool ns = (a == 0);
    const String speedName = axis[a];
    const String modeName = String("mode_") + axis[a];
    const String revName = String("rev_") + axis[a];
    BeltMode m = BeltMode::FOLLOW_LIGHTS;

    const int rs = readIntArg(speedName, 0, 100, v);
    const long speedV = v;
    if (rs < 0) badName = speedName;
    const int rm = readModeArg(modeName, m);
    if (rm < 0) badName = modeName;
    const int rr = readIntArg(revName, 0, 1, v);
    const long revV = v;
    if (rr < 0) badName = revName;

    for (uint8_t i = 0; i < NUM_LANES; i++) {
      if (LANE_PINS[i].nsGroup != ns) continue;
      if (rs > 0) next.lane[i].speed = speedV;
      if (rm > 0) next.lane[i].mode = m;
      if (rr > 0) next.lane[i].reverse = (revV == 1);
    }
  }
  r = readIntArg("min_power", 0, 60, v);
  if (r < 0) badName = "min_power"; else if (r > 0) for (uint8_t i = 0; i < NUM_LANES; i++) next.lane[i].minPower = v;
  r = readIntArg("brake", 0, 1, v);
  if (r < 0) badName = "brake"; else if (r > 0) for (uint8_t i = 0; i < NUM_LANES; i++) next.lane[i].brake = (v == 1);

  r = readIntArg("yellow", 0, 100, v);
  if (r < 0) badName = "yellow"; else if (r > 0) next.yellowPct = v;

  if (server.hasArg("ramp")) {
    String s = server.arg("ramp");
    s.trim();
    bool ok = s.length() > 0 && s.length() <= 5;
    int dots = 0;
    for (unsigned int i = 0; ok && i < s.length(); i++) {
      if (s[i] == '.') dots++;
      else if (s[i] < '0' || s[i] > '9') ok = false;
    }
    const float seconds = s.toFloat();
    if (!ok || dots > 1 || seconds > 10.0f) badName = "ramp";
    else next.rampTenths = static_cast<uint16_t>(seconds * 10.0f + 0.5f);
  }

  long estop = -1, test = -1, testLane = -1;
  if (readIntArg("estop", 0, 1, estop) < 0) badName = "estop";
  if (readIntArg("test", 0, BELT_TEST_MAX_S, test) < 0) badName = "test";

  if (readIntArg("test_lane", 0, NUM_LANES - 1, testLane) < 0) badName = "test_lane";

  if (badName.length() > 0) {
    server.send(400, "text/plain", String("REJECTED: bad value for ") + badName);
    return;
  }

  bool settingsChanged = next.yellowPct != belt.yellowPct || next.rampTenths != belt.rampTenths;
  for (uint8_t i = 0; i < NUM_LANES; i++) {
    if (!laneSettingsEqual(next.lane[i], belt.lane[i])) settingsChanged = true;
    if (next.lane[i].reverse != belt.lane[i].reverse) laneNowPct[i] = 0;
  }

  belt = next;

  if (estop >= 0) {
    beltEstop = (estop == 1);
    if (beltEstop) {
      beltTestActive = false;
      for (uint8_t i = 0; i < NUM_LANES; i++) laneNowPct[i] = 0;
    }
    Serial.println(beltEstop ? "BELTS: EMERGENCY STOP" : "BELTS: resumed");
  }
  if (test >= 0 && !beltEstop) {
    beltTestActive = test > 0;
    beltTestMs = test * 1000UL;
    beltTestStartMs = millis();
    if (testLane >= 0) {
      beltTestFirst = static_cast<uint8_t>(testLane);
      beltTestCount = 1;
    } else {
      beltTestFirst = 0;
      beltTestCount = NUM_LANES;
    }
    if (beltTestActive) {
      Serial.print("BELTS: test, ");
      if (testLane >= 0) {
        Serial.print("lane ");
        Serial.print(static_cast<char>(LANE_PINS[beltTestFirst].letter - 32));
      } else {
        Serial.print("N, S, E, W in turn");
      }
      Serial.print(", ");
      Serial.print(test);
      Serial.println(" s each");
    }
  }

  if (settingsChanged) {
    beltSavePending = true;
    beltSaveDueMs = millis() + BELT_SAVE_DELAY_MS;
    Serial.print("BELTS: ");
    Serial.println(beltJson());
  }

  server.send(200, "application/json", beltJson());
}

void configureOutputPin(uint8_t pin) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
}

void turnAllLightsOff() {
  digitalWrite(NS_RED_PIN, LOW);
  digitalWrite(NS_YELLOW_PIN, LOW);
  digitalWrite(NS_GREEN_PIN, LOW);

  digitalWrite(EW_RED_PIN, LOW);
  digitalWrite(EW_YELLOW_PIN, LOW);
  digitalWrite(EW_GREEN_PIN, LOW);
}

const char* getStateName(TrafficState state) {
  switch (state) {
    case TrafficState::NS_GREEN:
      return "NS GREEN";

    case TrafficState::NS_YELLOW:
      return "NS YELLOW";

    case TrafficState::ALL_RED_BEFORE_EW:
    case TrafficState::ALL_RED_BEFORE_NS:
      return "ALL RED";

    case TrafficState::EW_GREEN:
      return "EW GREEN";

    case TrafficState::EW_YELLOW:
      return "EW YELLOW";
  }

  return "UNKNOWN";
}

void applyTrafficState(TrafficState newState) {
  currentState = newState;
  stateStartTimeMs = millis();

  turnAllLightsOff();

  switch (currentState) {
    case TrafficState::NS_GREEN:
      digitalWrite(NS_GREEN_PIN, HIGH);
      digitalWrite(EW_RED_PIN, HIGH);
      break;

    case TrafficState::NS_YELLOW:
      digitalWrite(NS_YELLOW_PIN, HIGH);
      digitalWrite(EW_RED_PIN, HIGH);
      break;

    case TrafficState::ALL_RED_BEFORE_EW:
    case TrafficState::ALL_RED_BEFORE_NS:
      digitalWrite(NS_RED_PIN, HIGH);
      digitalWrite(EW_RED_PIN, HIGH);
      break;

    case TrafficState::EW_GREEN:
      digitalWrite(NS_RED_PIN, HIGH);
      digitalWrite(EW_GREEN_PIN, HIGH);
      break;

    case TrafficState::EW_YELLOW:
      digitalWrite(NS_RED_PIN, HIGH);
      digitalWrite(EW_YELLOW_PIN, HIGH);
      break;
  }

  Serial.print("[Intersection ");
  Serial.print(INTERSECTION_ID);
  Serial.print("] State: ");
  Serial.println(getStateName(currentState));
}

unsigned long getCurrentStateDurationMs() {
  switch (currentState) {
    case TrafficState::NS_GREEN:
      return nsGreenTimeMs;

    case TrafficState::NS_YELLOW:
      return yellowTimeMs;

    case TrafficState::ALL_RED_BEFORE_EW:
    case TrafficState::ALL_RED_BEFORE_NS:
      return ALL_RED_SECONDS * 1000UL;

    case TrafficState::EW_GREEN:
      return ewGreenTimeMs;

    case TrafficState::EW_YELLOW:
      return yellowTimeMs;
  }

  return 1000;
}

TrafficState getNextState() {
  switch (currentState) {
    case TrafficState::NS_GREEN:
      return TrafficState::NS_YELLOW;

    case TrafficState::NS_YELLOW:
      return TrafficState::ALL_RED_BEFORE_EW;

    case TrafficState::ALL_RED_BEFORE_EW:
      return TrafficState::EW_GREEN;

    case TrafficState::EW_GREEN:
      return TrafficState::EW_YELLOW;

    case TrafficState::EW_YELLOW:
      return TrafficState::ALL_RED_BEFORE_NS;

    case TrafficState::ALL_RED_BEFORE_NS:
      return TrafficState::NS_GREEN;
  }

  return TrafficState::NS_GREEN;
}

void applyPendingTimingIfAvailable() {
  if (!newTimingPending) {
    return;
  }

  nsGreenTimeMs = pendingNsGreenTimeMs;
  ewGreenTimeMs = pendingEwGreenTimeMs;

  newTimingPending = false;

  Serial.println();
  Serial.println("================================");
  Serial.println("NEW AI TIMING APPLIED");
  Serial.println("================================");

  Serial.print("NS Green: ");
  Serial.print(nsGreenTimeMs / 1000);
  Serial.println(" seconds");

  Serial.print("EW Green: ");
  Serial.print(ewGreenTimeMs / 1000);
  Serial.println(" seconds");

  Serial.print("Yellow: ");
  Serial.print(yellowTimeMs / 1000);
  Serial.println(" seconds");

  Serial.println("================================");
}

constexpr unsigned long FLASH_TOGGLE_MS = 300;
bool flashActive = false;
bool flashOn = false;
bool flashNsPhase = true;
unsigned long flashStartMs = 0;
unsigned long flashPhaseMs = 0;
unsigned long flashLastToggleMs = 0;
unsigned long flashSavedElapsedMs = 0;

void setGroupLights(bool ns, bool on) {
  const uint8_t level = on ? HIGH : LOW;
  digitalWrite(ns ? NS_RED_PIN : EW_RED_PIN, level);
  digitalWrite(ns ? NS_YELLOW_PIN : EW_YELLOW_PIN, level);
  digitalWrite(ns ? NS_GREEN_PIN : EW_GREEN_PIN, level);
}

void startFlash(unsigned long phaseMs) {
  if (!flashActive) {
    flashSavedElapsedMs = millis() - stateStartTimeMs;
  }
  flashActive = true;
  flashPhaseMs = phaseMs;
  flashStartMs = millis();
  flashLastToggleMs = flashStartMs;
  flashNsPhase = true;
  flashOn = true;
  turnAllLightsOff();
  setGroupLights(true, true);
}

void updateFlash() {
  if (!flashActive) return;
  const unsigned long now = millis();
  const unsigned long elapsed = now - flashStartMs;

  if (elapsed >= 2 * flashPhaseMs) {
    flashActive = false;
    applyTrafficState(currentState);
    stateStartTimeMs = millis() - flashSavedElapsedMs;
    return;
  }

  const bool nsPhase = elapsed < flashPhaseMs;
  if (nsPhase != flashNsPhase) {
    flashNsPhase = nsPhase;
    turnAllLightsOff();
    flashOn = true;
    flashLastToggleMs = now;
    setGroupLights(nsPhase, true);
  } else if (now - flashLastToggleMs >= FLASH_TOGGLE_MS) {
    flashLastToggleMs = now;
    flashOn = !flashOn;
    setGroupLights(nsPhase, flashOn);
  }
}

void updateTrafficStateMachine() {
  const unsigned long elapsedMs =
      millis() - stateStartTimeMs;

  if (elapsedMs < getCurrentStateDurationMs()) {
    return;
  }

  TrafficState nextState = getNextState();

  if (
      currentState == TrafficState::ALL_RED_BEFORE_NS &&
      nextState == TrafficState::NS_GREEN
  ) {
    applyPendingTimingIfAvailable();
  }

  applyTrafficState(nextState);
}

void beginWiFiConnection() {
  Serial.println();
  Serial.print("Connecting to Wi-Fi: ");
  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  lastWiFiReconnectAttemptMs = millis();
}

void updateWiFiConnection() {
  const bool connected =
      WiFi.status() == WL_CONNECTED;

  if (connected && !previousWiFiConnected) {
    Serial.println();
    Serial.println("Wi-Fi connected!");
    if (wifiWasLost) {
      noteEvent("Wi-Fi was lost and has reconnected");
      wifiWasLost = false;
    }

    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());

    Serial.print("MAC Address: ");
    Serial.println(WiFi.macAddress());
  }

  if (!connected && previousWiFiConnected) {
    Serial.println();
    Serial.println("WARNING: Wi-Fi connection lost.");
    wifiWasLost = true;
    noteEvent("Wi-Fi lost");
    Serial.println(
        "Traffic lights will continue running locally."
    );
  }

  previousWiFiConnected = connected;

  if (
      !connected &&
      millis() - lastWiFiReconnectAttemptMs >=
          WIFI_RECONNECT_INTERVAL_MS
  ) {
    lastWiFiReconnectAttemptMs = millis();

    Serial.println("Attempting Wi-Fi reconnection...");

    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

bool timingIsSafe(const TimingCommand& command) {
  if (
      command.nsGreenSeconds < MIN_GREEN_SECONDS ||
      command.nsGreenSeconds > MAX_GREEN_SECONDS
  ) {
    return false;
  }

  if (
      command.ewGreenSeconds < MIN_GREEN_SECONDS ||
      command.ewGreenSeconds > MAX_GREEN_SECONDS
  ) {
    return false;
  }

  return true;
}

bool parseTimingCommand(
    const String& commandText,
    TimingCommand& command
) {
  unsigned int intersection;
  unsigned int nsGreen;
  unsigned int ewGreen;
  unsigned int yellow;
  unsigned long sequence;

  const int valuesRead = sscanf(
      commandText.c_str(),
      "SET,%u,%u,%u,%lu",
      &intersection,
      &nsGreen,
      &ewGreen,
      &sequence
  );

  if (valuesRead != 4) {
    return false;
  }

  if (
      intersection > 255 ||
      nsGreen > 65535 ||
      ewGreen > 65535
  ) {
    return false;
  }

  command.intersectionId =
      static_cast<uint8_t>(intersection);

  command.nsGreenSeconds =
      static_cast<uint16_t>(nsGreen);

  command.ewGreenSeconds =
      static_cast<uint16_t>(ewGreen);

  command.sequenceNumber = sequence;

  return true;
}

int processTimingCommand(const String& commandText) {
  TimingCommand command;

  Serial.println();
  Serial.print("Received packet: ");
  Serial.println(commandText);

  if (!parseTimingCommand(commandText, command)) {
    Serial.println("ERROR: Invalid command format");
    Serial.println(
        "Expected: SET,intersection,NS,EW,sequence"
    );
    noteEvent("rejected: bad command format");
    return 1;
  }

  if (command.intersectionId != INTERSECTION_ID) {
    Serial.println(
        "IGNORED: Packet belongs to another intersection"
    );
    noteEvent("ignored: command was for the other intersection");
    return 2;
  }

  if (command.sequenceNumber <= lastSequenceNumber) {
    Serial.println(
        "IGNORED: Old or duplicate command sequence"
    );
    noteEvent("rejected: old or duplicate sequence number");
    return 3;
  }

  if (!timingIsSafe(command)) {
    Serial.println(
        "ERROR: Unsafe timing command rejected"
    );
    noteEvent("rejected: green time outside the allowed range");
    return 4;
  }

  pendingNsGreenTimeMs =
    command.nsGreenSeconds * 1000UL;

  pendingEwGreenTimeMs =
    command.ewGreenSeconds * 1000UL;

  newTimingPending = true;

  lastSequenceNumber = command.sequenceNumber;
  lastValidCommandMs = millis();
  fallbackMode = false;

  noteEvent("timing accepted");
  Serial.print("ACK,");
  Serial.print(INTERSECTION_ID);
  Serial.print(",");
  Serial.println(lastSequenceNumber);

  Serial.println("New timing received and queued:");

  Serial.print("NS green: ");
  Serial.print(command.nsGreenSeconds);
  Serial.println(" seconds");

  Serial.print("EW green: ");
  Serial.print(command.ewGreenSeconds);
  Serial.println(" seconds");

  Serial.print("Yellow: ");
  Serial.print(yellowTimeMs / 1000);
  Serial.println(" seconds (default)");

  return 0;
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    const char incomingCharacter = Serial.read();

    if (incomingCharacter == '\n') {
      serialBuffer.trim();

      if (serialBuffer.length() > 0) {
        processTimingCommand(serialBuffer);
      }

      serialBuffer = "";
    } else if (incomingCharacter != '\r') {
      serialBuffer += incomingCharacter;

      if (serialBuffer.length() > 100) {
        serialBuffer = "";

        Serial.println(
            "ERROR: Communication packet too long"
        );
      }
    }
  }
}

void activateDefaultTiming() {
  nsGreenTimeMs =
      DEFAULT_NS_GREEN_SECONDS * 1000UL;

  ewGreenTimeMs =
      DEFAULT_EW_GREEN_SECONDS * 1000UL;

  yellowTimeMs =
      DEFAULT_YELLOW_SECONDS * 1000UL;

  fallbackMode = true;

  Serial.println();
  noteEvent("no valid command for 6 min: default timing active");
  Serial.println(
      "WARNING: AI communication timeout"
  );

  Serial.println(
      "Fallback traffic timing activated"
  );
}

void checkCommunicationTimeout() {
  if (fallbackMode || lastValidCommandMs == 0) {
    return;
  }

  if (
      millis() - lastValidCommandMs >=
      COMMUNICATION_TIMEOUT_MS
  ) {
    activateDefaultTiming();
  }
}

void printSystemStatus() {
  if (
      millis() - lastStatusPrintMs <
      STATUS_PRINT_INTERVAL_MS
  ) {
    return;
  }

  lastStatusPrintMs = millis();

  Serial.println();
  Serial.println("----- Controller Status -----");

  Serial.print("Intersection: ");
  Serial.println(INTERSECTION_ID);

  Serial.print("Current state: ");
  Serial.println(getStateName(currentState));

  Serial.print("Control mode: ");
  Serial.println(
      fallbackMode
          ? "DEFAULT / FALLBACK"
          : "EXTERNAL COMMAND"
  );

  Serial.print("Last command sequence: ");
  Serial.println(lastSequenceNumber);

  Serial.print("Wi-Fi status: ");

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("CONNECTED");

    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("DISCONNECTED");
  }

  Serial.println("-----------------------------");
}

void setup() {
  Serial.begin(115200);
  delay(500);

  configureOutputPin(NS_RED_PIN);
  configureOutputPin(NS_YELLOW_PIN);
  configureOutputPin(NS_GREEN_PIN);

  configureOutputPin(EW_RED_PIN);
  configureOutputPin(EW_YELLOW_PIN);
  configureOutputPin(EW_GREEN_PIN);

  beginBelts();

  applyTrafficState(TrafficState::NS_GREEN);

  Serial.println();
  Serial.println("================================");
  Serial.println("ESP32 SMART TRAFFIC CONTROLLER");
  Serial.println("================================");

  Serial.print("Intersection ID: ");
  Serial.println(INTERSECTION_ID);

  Serial.println(
      "Serial command example:"
  );

  Serial.println(
      "SET,1,10,6,2,1"
  );

  beginWiFiConnection();

  server.on("/", []() {
  server.send(
    200,
    "text/plain",
    "ESP32 Smart Traffic Controller is online"
  );
});

server.on("/set", handleSetTiming);
    server.on("/flash", handleFlash);
    server.on("/state", handleState);
    server.on("/motor", handleMotor);

server.begin();

Serial.println("HTTP server started");
}

void loop() {
  readSerialCommands();
  updateWiFiConnection();

  if (WiFi.status() == WL_CONNECTED) {
    server.handleClient();
  }

  updateFlash();
  if (!flashActive) {
    updateTrafficStateMachine();
  }
  updateBelts();
  checkCommunicationTimeout();
  printSystemStatus();
}
const char* rejectReason(int result) {
  switch (result) {
    case 1: return "invalid format";
    case 2: return "wrong intersection";
    case 3: return "old or duplicate sequence";
    case 4: return "green time outside allowed range";
  }
  return "unknown";
}

void handleSetTiming() {
  if (
      !server.hasArg("ns") ||
      !server.hasArg("ew") ||
      !server.hasArg("sequence")
  ) {
    server.send(
        400,
        "text/plain",
        "Missing ns, ew, or sequence"
    );
    return;
  }

  String packet =
      "SET," +
      String(INTERSECTION_ID) + "," +
      server.arg("ns") + "," +
      server.arg("ew") + "," +
      server.arg("sequence");

  Serial.print("HTTP command received: ");
  Serial.println(packet);

  const int result = processTimingCommand(packet);

  if (result == 0) {
    server.send(
        200,
        "text/plain",
        "ACK," + String(INTERSECTION_ID) + "," + server.arg("sequence")
    );
  } else {
    server.send(
        409,
        "text/plain",
        String("REJECTED: ") + rejectReason(result)
    );
  }
}

void handleFlash() {
  unsigned long seconds = 3;
  if (server.hasArg("seconds")) {
    seconds = server.arg("seconds").toInt();
    if (seconds < 1) seconds = 1;
    if (seconds > 5) seconds = 5;
  }
  Serial.print("HTTP flash test: NS lights, then EW lights, ");
  Serial.print(seconds);
  Serial.println(" s each");
  startFlash(seconds * 1000UL);
  server.send(200, "text/plain", "FLASH," + String(INTERSECTION_ID));
}

void handleState() {
  const char* phase = "NS_GREEN";
  switch (currentState) {
    case TrafficState::NS_GREEN: phase = "NS_GREEN"; break;
    case TrafficState::NS_YELLOW: phase = "NS_YELLOW"; break;
    case TrafficState::EW_GREEN: phase = "EW_GREEN"; break;
    case TrafficState::EW_YELLOW: phase = "EW_YELLOW"; break;
    default: phase = "ALL_RED"; break;
  }
  const unsigned long elapsedMs = flashActive ? flashSavedElapsedMs : millis() - stateStartTimeMs;
  const unsigned long durationMs = getCurrentStateDurationMs();
  const unsigned long remainingMs = elapsedMs >= durationMs ? 0 : durationMs - elapsedMs;

  String json = "{\"intersection\":" + String(INTERSECTION_ID);
  json += ",\"phase\":\"" + String(phase) + "\"";
  json += ",\"remaining_s\":" + String(remainingMs / 1000.0, 1);
  json += ",\"ns_green_s\":" + String(nsGreenTimeMs / 1000UL);
  json += ",\"ew_green_s\":" + String(ewGreenTimeMs / 1000UL);
  json += ",\"pending\":" + String(newTimingPending ? "true" : "false");
  json += ",\"flash\":" + String(flashActive ? "true" : "false");
  json += ",\"fallback\":" + String(fallbackMode ? "true" : "false");
  json += ",\"last_event\":\"" + lastEvent + "\"";
  json += ",\"event_age_s\":" + String(lastEventMs == 0 ? -1L : (long)((millis() - lastEventMs) / 1000UL));
  json += ",\"belt\":" + beltJson() + "}";
  server.send(200, "application/json", json);
}

void startHttpServer() {

    server.on("/", []() {
        server.send(
            200,
            "text/plain",
            "ESP32 Smart Traffic Controller is online"
        );
    });

    server.on("/set", handleSetTiming);
    server.on("/flash", handleFlash);
    server.on("/state", handleState);
    server.on("/motor", handleMotor);

    server.begin();

    Serial.println("HTTP server started");
}
