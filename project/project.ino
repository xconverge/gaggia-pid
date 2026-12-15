// Gaggia Classic PID controller (ESP8266 + MAX31865 PT100 + SSR)
//
// All temperatures are in degrees Fahrenheit.

#include <Adafruit_MAX31865.h>
#include <ArduinoJson.h>
#include <EEPROM.h>
#include <ESP8266WebServer.h>
#include <ESP8266WiFi.h>
#include <ESP8266HTTPUpdateServer.h>
#include <ESP8266mDNS.h>
#include <MQTT.h>  // https://github.com/256dpi/arduino-mqtt

#include "PidController.h"
#include "RelayAutotune.h"
#include "secrets.h"

#define FIRMWARE_VERSION "2.0.1"

#ifndef MQTT_PORT
#define MQTT_PORT 1883
#endif

// ---------------------------------------------------------------------------
// Hardware
// ---------------------------------------------------------------------------
const uint8_t RELAY_PIN = 0;  // D3
const uint8_t MAX_CLK = 14;   // D5
const uint8_t MAX_SDO = 12;   // D6
const uint8_t MAX_SDI = 13;   // D7
const uint8_t MAX_CS = 4;     // D2

// Optional brew/pump sense input (e.g. an optocoupler across the pump), active
// LOW with internal pull-up. When wired, a shot starts when the pump switches
// on. -1 disables it and shots are detected from the temperature slope instead.
// Can also be defined in secrets.h.
#ifndef BREW_SENSE_PIN
#define BREW_SENSE_PIN -1
#endif

// Rref resistor: 430.0 for PT100, 4300.0 for PT1000
const float RREF = 430.0f;
// Nominal 0 C resistance: 100.0 for PT100, 1000.0 for PT1000
const float RNOMINAL = 100.0f;

// ---------------------------------------------------------------------------
// Timing
// ---------------------------------------------------------------------------
// Control loop period. Each MAX31865 one-shot read blocks for ~75 ms, so the
// sensor is read once per tick rather than every loop().
const uint32_t SAMPLE_MS = 500;
// Time-proportioning window for the SSR
const uint32_t PWM_WINDOW_MS = 5000;
const uint32_t PWM_MIN_ON_MS = 100;
const uint32_t STATUS_INTERVAL_MS = 1000;
// Derivative low-pass filter time constant
const float D_FILTER_TAU_S = 2.0f;

// ---------------------------------------------------------------------------
// Limits and safety
// ---------------------------------------------------------------------------
// Heater is always forced off at/above this temperature
const float MAX_BOILER_TEMP_F = 315.0f;
const float BREW_SETPOINT_MIN_F = 1.0f;
const float BREW_SETPOINT_MAX_F = 221.1f;
const float STEAM_SETPOINT_MAX_F = 305.0f;
const float STEAM_DURATION_MAX_S = 20.0f * 60.0f;
const uint32_t STEAM_DEFAULT_S = 300;

// Readings outside this range are treated as sensor faults
const float SENSOR_MIN_F = 32.0f;
const float SENSOR_MAX_F = 400.0f;
// Consecutive failed reads before the sensor is reported as faulted (the heater
// is switched off on every failed read regardless)
const uint8_t SENSOR_FAULTS_BEFORE_FLAG = 3;

// Thermal runaway: if the heater duty stays at/above RUNAWAY_DUTY for
// RUNAWAY_WINDOW_MS and the temperature rises less than RUNAWAY_MIN_RISE_F, the
// sensor is probably not reading the boiler. Latch the heater off until
// POST /reset or a power cycle. A continuous hot-water draw of 5+ minutes
// could also trip this.
const float RUNAWAY_DUTY = 90.0f;
const uint32_t RUNAWAY_WINDOW_MS = 5UL * 60UL * 1000UL;
const float RUNAWAY_MIN_RISE_F = 5.0f;

// Gain ranges accepted by /set and when loading from EEPROM
const float KP_MAX = 100.0f;
const float KI_MAX = 10.0f;
const float KD_MAX = 500.0f;

// ---------------------------------------------------------------------------
// Steam (via /steam endpoint)
// ---------------------------------------------------------------------------
// Heater on at or below (target - STEAM_HYST_F)
const float STEAM_HYST_F = 5.0f;
// Heater off once (temp + rise rate * STEAM_ANTICIPATION_S) reaches target,
// to compensate for element lag
const float STEAM_ANTICIPATION_S = 4.0f;

// ---------------------------------------------------------------------------
// Shot detection, brew boost (feed-forward) and shot events
// ---------------------------------------------------------------------------
// Slope is measured across this span of samples. One PWM window, so the
// ripple from the heater switching on and off within a window cancels out.
const uint32_t SLOPE_WINDOW_MS = PWM_WINDOW_MS;
// Only detect a shot when the boiler is within this band of the brew setpoint.
// A fall from further above it is the boiler cooling after steam, or settling
// from an overshoot while water is still flowing, not a new shot.
const float SHOT_BAND_BELOW_F = 15.0f;
const float SHOT_BAND_ABOVE_F = 2.0f;
// The temperature can fall more than once during one pull (e.g. after a
// boost), so the slope doesn't start a new shot within this long of the last
const uint32_t SHOT_MIN_INTERVAL_MS = 60000;
// A shot has recovered once the boiler is back within this of the setpoint
const float SHOT_RECOVERED_BAND_F = 1.0f;
// A new shot can start before the previous one recovered once the boiler has
// risen this far off the previous shot's low
const float SHOT_REARM_RISE_F = 2.0f;
// Brew boost ends once the boiler is rising and (temp + rise rate * this)
// reaches the setpoint: the element keeps heating after it is switched off
const float BOOST_ANTICIPATION_S = 4.0f;
// After recovery, keep watching this long to measure overshoot
const uint32_t SHOT_OVERSHOOT_WINDOW_MS = 90000;
// Give up on a shot that hasn't recovered after this long
const uint32_t SHOT_TIMEOUT_MS = 5UL * 60UL * 1000UL;

// ---------------------------------------------------------------------------
// Ready indicator
// ---------------------------------------------------------------------------
const float READY_BAND_F = 2.0f;
const uint32_t READY_HOLD_MS = 60000;
// If the boiler is already this close to the setpoint at power-on, the machine
// was on recently and the group is assumed warm, so warm-up is skipped
const float WARM_START_MARGIN_F = 30.0f;

// ---------------------------------------------------------------------------
// Network
// ---------------------------------------------------------------------------
const char *DEVICE_NAME = "espresso";
const char *STATUS_TOPIC = "espresso/status";
const char *AVAIL_TOPIC = "espresso/availability";
const char *SHOT_TOPIC = "espresso/shot";
// Commands (sent by the Home Assistant controls). Don't publish them retained:
// a retained "ON" would start steam on every reconnect.
const char *COMMAND_TOPICS = "espresso/set/+";
const char *SETPOINT_COMMAND_TOPIC = "espresso/set/setpoint";
const char *STEAM_COMMAND_TOPIC = "espresso/set/steam";
const char *DISCOVERY_PREFIX = "homeassistant";
// Lower end of the Home Assistant setpoint control (HTTP accepts lower)
const float HA_SETPOINT_MIN_F = 180.0f;
const uint32_t MQTT_BACKOFF_MIN_MS = 2000;
const uint32_t MQTT_BACKOFF_MAX_MS = 60000;

#if ARDUINOJSON_VERSION_MAJOR >= 7
#define JSON_DOC(name, size6) JsonDocument name
#else
#define JSON_DOC(name, size6) DynamicJsonDocument name(size6)
#endif

// ---------------------------------------------------------------------------
// Persistent settings
// ---------------------------------------------------------------------------
// Every field is 4 bytes so the struct has no padding (the CRC covers raw
// bytes).
struct Settings {
  uint32_t magic;
  uint32_t version;
  float setpoint;
  float kp;
  float ki;
  float kd;
  float beta;  // setpoint weight: 0 = P on measurement, 1 = P on error
  uint32_t boostEnabled;
  float boostSlope;    // deg F/s drop that counts as a shot starting
  uint32_t boostMs;    // max boost duration
  uint32_t warmupMin;  // minutes after power-on before Ready can be true
  float steamSetpoint;    // used by /steam and the Home Assistant switch
  uint32_t steamSeconds;  // when no duration is given
  uint32_t crc;
};

const uint32_t SETTINGS_MAGIC = 0x47504944;  // "GPID"
const uint32_t SETTINGS_VERSION = 3;
const size_t EEPROM_SIZE = 128;
static_assert(sizeof(Settings) <= EEPROM_SIZE, "Settings too large");

enum Mode { MODE_PID, MODE_BOOST, MODE_STEAM, MODE_AUTOTUNE, MODE_FAULT };

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------
Adafruit_MAX31865 thermo(MAX_CS, MAX_SDI, MAX_SDO, MAX_CLK);
ESP8266WebServer server(80);
ESP8266HTTPUpdateServer httpUpdater;
WiFiClient net;
MQTTClient mqttClient(1024);

PidController pid;
RelayAutotune autotune;

Settings settings;
const char *settingsSource = "defaults";

Mode mode = MODE_PID;
const char *faultReason = "";

// Sensor
float tempActual = 0;
bool haveTemp = false;
uint8_t sensorFaultCount = 0;
uint8_t lastFaultCode = 0;

// Temperature history for slope detection
const int HIST_LEN = SLOPE_WINDOW_MS / SAMPLE_MS + 2;
float histTemp[HIST_LEN];
uint32_t histMs[HIST_LEN];
int histHead = 0;
int histCount = 0;
float slopeFps = 0;

// Control
float duty = 0;  // 0..100
bool heaterOn = false;
uint32_t lastSampleMs = 0;
uint32_t lastPidMs = 0;
uint32_t windowStartMs = 0;

// Steam
float steamTarget = 0;
uint32_t steamStartMs = 0;
uint32_t steamDurationMs = 0;
bool steamHeating = false;

// Brew boost
uint32_t boostStartMs = 0;
float boostSavedOutput = 0;

// Shot tracking
bool pumpWasOn = false;
bool pumpStarted = false;  // pump switched on this tick (brew sense pin)
bool shotActive = false;
bool shotStartedOnce = false;
bool shotRecovered = false;
bool shotBoosted = false;
uint32_t shotStartMs = 0;
uint32_t shotRecoveredMs = 0;
uint32_t shotBoostMs = 0;
float shotStartTemp = 0;
float shotMinTemp = 0;
float shotMaxAfter = 0;
uint32_t shotCount = 0;
// Last completed shot, for /json
float lastShotDrop = 0;
float lastShotRecoverS = 0;
float lastShotOvershoot = 0;

// Runaway watchdog
bool runawayTracking = false;
uint32_t runawayStartMs = 0;
float runawayStartTemp = 0;

// Ready
bool inBand = false;
uint32_t inBandSinceMs = 0;
bool ready = false;
bool warmStart = false;
// Latched so the warm-up doesn't restart when millis() wraps (~49.7 days)
bool warmupDone = false;

// Network
bool wifiWasConnected = false;
bool mdnsStarted = false;
bool mqttAttempted = false;
uint32_t mqttLastAttemptMs = 0;
uint32_t mqttBackoffMs = MQTT_BACKOFF_MIN_MS;
uint32_t lastStatusMs = 0;

// Loop timing telemetry
uint32_t loopMaxMs = 0;
uint32_t loopMaxReportedMs = 0;

char jsonBuf[1024];

// ---------------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------------
bool inRange(float v, float lo, float hi) {
  // False for NaN as well as out-of-range values
  return v >= lo && v <= hi;
}

// Round to 2 decimal places for telemetry
float r2(float v) { return roundf(v * 100.0f) / 100.0f; }

uint32_t crc32(const uint8_t *data, size_t len) {
  uint32_t crc = 0xFFFFFFFF;
  while (len--) {
    crc ^= *data++;
    for (int k = 0; k < 8; k++) {
      crc = (crc >> 1) ^ (0xEDB88320 & (0 - (crc & 1)));
    }
  }
  return ~crc;
}

uint32_t settingsCrc(const Settings &s) {
  return crc32((const uint8_t *)&s, offsetof(Settings, crc));
}

bool settingsValid(const Settings &s) {
  return inRange(s.setpoint, BREW_SETPOINT_MIN_F, BREW_SETPOINT_MAX_F) &&
         inRange(s.kp, 0, KP_MAX) && inRange(s.ki, 0, KI_MAX) &&
         inRange(s.kd, 0, KD_MAX) && inRange(s.beta, 0, 1) &&
         s.boostEnabled <= 1 && inRange(s.boostSlope, 0.05f, 10.0f) &&
         s.boostMs <= 60000 && s.warmupMin <= 60 &&
         inRange(s.steamSetpoint, 1, STEAM_SETPOINT_MAX_F) &&
         s.steamSeconds >= 1 && s.steamSeconds <= STEAM_DURATION_MAX_S;
}

Settings defaultSettings() {
  Settings s;
  memset(&s, 0, sizeof(s));
  s.magic = SETTINGS_MAGIC;
  s.version = SETTINGS_VERSION;
  s.setpoint = 216.0f;
  s.kp = 4.5f;
  s.ki = 0.037f;
  s.kd = 0.68f;
  s.beta = 0.0f;
  // Off until tuned on the machine: on a Gaggia Classic, 10 s of boost
  // overshot by ~10F and the PID alone recovers quickly
  s.boostEnabled = 0;
  s.boostSlope = 0.5f;
  s.boostMs = 3000;
  s.warmupMin = 15;
  s.steamSetpoint = 295.0f;
  s.steamSeconds = STEAM_DEFAULT_S;
  return s;
}

void loadSettings() {
  EEPROM.begin(EEPROM_SIZE);

  Settings s;
  EEPROM.get(0, s);
  if (s.magic == SETTINGS_MAGIC && s.version == SETTINGS_VERSION &&
      s.crc == settingsCrc(s) && settingsValid(s)) {
    settings = s;
    settingsSource = "eeprom";
    Serial.println("Loaded settings from EEPROM");
    return;
  }

  // Blank, corrupt or older-format EEPROM: start from defaults
  settings = defaultSettings();
  settingsSource = "defaults";
  Serial.println("No valid settings in EEPROM, using defaults");
}

void saveSettings() {
  settings.magic = SETTINGS_MAGIC;
  settings.version = SETTINGS_VERSION;
  settings.crc = settingsCrc(settings);
  EEPROM.put(0, settings);
  EEPROM.commit();
  settingsSource = "eeprom";
}

void applyTunings() {
  pid.setTunings(settings.kp, settings.ki, settings.kd, settings.beta);
}

// Strict number parse: the whole string must be a number within lo..hi
bool parseFloat(String v, float lo, float hi, float &out) {
  v.trim();
  char *end = nullptr;
  const float f = strtof(v.c_str(), &end);
  if (v.length() == 0 || *end != '\0' || !inRange(f, lo, hi)) return false;
  out = f;
  return true;
}

// ---------------------------------------------------------------------------
// Sensor
// ---------------------------------------------------------------------------
// Callendar-Van Dusen for T >= 0 C (same maths as the Adafruit library)
float rtdToFahrenheit(uint16_t rtd) {
  const float A = 3.9083e-3f;
  const float B = -5.775e-7f;
  const float rt = (float)rtd / 32768.0f * RREF;
  const float c =
      (sqrtf(A * A - 4.0f * B + 4.0f * B * rt / RNOMINAL) - A) / (2.0f * B);
  return c * 9.0f / 5.0f + 32.0f;
}

void printFault(uint8_t fault) {
  Serial.print("Sensor fault 0x");
  Serial.println(fault, HEX);
  if (fault & MAX31865_FAULT_HIGHTHRESH) Serial.println("  RTD high threshold");
  if (fault & MAX31865_FAULT_LOWTHRESH) Serial.println("  RTD low threshold");
  if (fault & MAX31865_FAULT_REFINLOW) Serial.println("  REFIN- > 0.85 x bias");
  if (fault & MAX31865_FAULT_REFINHIGH)
    Serial.println("  REFIN- < 0.85 x bias, FORCE- open");
  if (fault & MAX31865_FAULT_RTDINLOW)
    Serial.println("  RTDIN- < 0.85 x bias, FORCE- open");
  if (fault & MAX31865_FAULT_OVUV) Serial.println("  Under/over voltage");
}

// One conversion per call (~75 ms). Returns false on any fault.
bool readSensor(float &tempF) {
  const uint16_t rtd = thermo.readRTD();
  const uint8_t fault = thermo.readFault();
  if (fault) {
    lastFaultCode = fault;
    printFault(fault);
    thermo.clearFault();
    return false;
  }

  const float t = rtdToFahrenheit(rtd);
  if (!inRange(t, SENSOR_MIN_F, SENSOR_MAX_F)) {
    lastFaultCode = 0xFF;  // implausible reading
    Serial.print("Implausible temperature: ");
    Serial.println(t);
    return false;
  }

  tempF = t;
  return true;
}

void pushHistory(uint32_t ms, float t) {
  histTemp[histHead] = t;
  histMs[histHead] = ms;
  histHead = (histHead + 1) % HIST_LEN;
  if (histCount < HIST_LEN) histCount++;
}

// deg F per second over SLOPE_WINDOW_MS
float computeSlope() {
  const int back = SLOPE_WINDOW_MS / SAMPLE_MS;
  if (histCount <= back) return 0;
  const int newest = (histHead - 1 + HIST_LEN) % HIST_LEN;
  const int older = (histHead - 1 - back + 2 * HIST_LEN) % HIST_LEN;
  const uint32_t span = histMs[newest] - histMs[older];
  if (span == 0) return 0;
  return (histTemp[newest] - histTemp[older]) * 1000.0f / (float)span;
}

bool sensorFaulted() { return sensorFaultCount >= SENSOR_FAULTS_BEFORE_FLAG; }

// ---------------------------------------------------------------------------
// Heater output
// ---------------------------------------------------------------------------
void setHeater(bool on) {
  if (on != heaterOn) {
    digitalWrite(RELAY_PIN, on ? HIGH : LOW);
    heaterOn = on;
  }
}

void driveHeater(uint32_t nowMs) {
  uint32_t elapsed = nowMs - windowStartMs;
  if (elapsed >= PWM_WINDOW_MS) {
    windowStartMs += (elapsed / PWM_WINDOW_MS) * PWM_WINDOW_MS;
    elapsed = nowMs - windowStartMs;
  }

  uint32_t onMs = (uint32_t)(duty * PWM_WINDOW_MS / 100.0f);
  if (onMs < PWM_MIN_ON_MS) onMs = 0;

  bool on = elapsed < onMs;
  if (!haveTemp || tempActual >= MAX_BOILER_TEMP_F || mode == MODE_FAULT) {
    on = false;
  }
  setHeater(on);
}

// ---------------------------------------------------------------------------
// Modes
// ---------------------------------------------------------------------------
float activeSetpoint() {
  return mode == MODE_STEAM ? steamTarget : settings.setpoint;
}

const char *modeName() {
  if (mode != MODE_FAULT && sensorFaulted()) return "sensor_fault";
  switch (mode) {
    case MODE_PID:
      return "pid";
    case MODE_BOOST:
      return "brew_boost";
    case MODE_STEAM:
      return "steam";
    case MODE_AUTOTUNE:
      return "autotune";
    case MODE_FAULT:
      return "fault";
  }
  return "unknown";
}

const char *tuneStateName() {
  switch (autotune.state()) {
    case RelayAutotune::IDLE:
      return "idle";
    case RelayAutotune::RUNNING:
      return "running";
    case RelayAutotune::DONE:
      return "done";
    case RelayAutotune::FAILED:
      return "failed";
  }
  return "unknown";
}

// Hand control back to the PID without a bump in output
void resumePid(uint32_t nowMs, float output) {
  pid.reset(settings.setpoint, tempActual, output);
  lastPidMs = nowMs;
  mode = MODE_PID;
}

// Make `next` the live settings (not persisted)
void applySettings(const Settings &next) {
  settings = next;
  applyTunings();
  if (mode == MODE_PID) resumePid(millis(), pid.output());
}

void latchFault(const char *reason) {
  if (mode == MODE_AUTOTUNE) autotune.cancel();
  mode = MODE_FAULT;
  faultReason = reason;
  duty = 0;
  setHeater(false);
  Serial.print("FAULT: ");
  Serial.println(reason);
}

void startSteam(float target, uint32_t durationMs) {
  if (mode == MODE_AUTOTUNE) autotune.cancel();
  steamTarget = target;
  steamDurationMs = durationMs;
  steamStartMs = millis();
  steamHeating = true;
  mode = MODE_STEAM;
}

void endSteam(uint32_t nowMs) {
  if (mode == MODE_STEAM) resumePid(nowMs, 0);
}

float steamDuty(float t) {
  const float rise = slopeFps > 0 ? slopeFps : 0;
  if (t + rise * STEAM_ANTICIPATION_S >= steamTarget) {
    steamHeating = false;
  } else if (t <= steamTarget - STEAM_HYST_F) {
    steamHeating = true;
  }
  return steamHeating ? 100.0f : 0.0f;
}

// Called every tick so a pump switch-on is seen as an edge: the pin stays
// active for the whole shot and must not start a new shot each tick.
void updatePumpSense() {
#if BREW_SENSE_PIN >= 0
  const bool on = digitalRead(BREW_SENSE_PIN) == LOW;
  pumpStarted = on && !pumpWasOn;
  pumpWasOn = on;
#endif
}

bool shotStarting(uint32_t nowMs, float t) {
  if (t > settings.setpoint + SHOT_BAND_ABOVE_F) return false;
#if BREW_SENSE_PIN >= 0
  // The pump input is authoritative when wired
  return pumpStarted;
#else
  // A new shot can be detected when none is being tracked, or once the
  // previous one is clearly recovering (temperature back up off its low), so
  // a second shot pulled during recovery is still caught but a single long
  // shot isn't counted twice
  if (shotActive && !shotRecovered && t < shotMinTemp + SHOT_REARM_RISE_F) {
    return false;
  }
  if (shotStartedOnce && nowMs - shotStartMs < SHOT_MIN_INTERVAL_MS) {
    return false;
  }
  if (t < settings.setpoint - SHOT_BAND_BELOW_F) return false;
  return slopeFps <= -settings.boostSlope;
#endif
}

void publishShot() {
  shotActive = false;
  shotCount++;
  lastShotDrop = shotStartTemp - shotMinTemp;
  lastShotRecoverS =
      shotRecovered ? (shotRecoveredMs - shotStartMs) / 1000.0f : -1.0f;
  lastShotOvershoot =
      shotRecovered ? fmaxf(0, shotMaxAfter - settings.setpoint) : 0;

  Serial.printf("Shot %lu: drop %.1fF, recovered in %.0fs, overshoot %.1fF\n",
                (unsigned long)shotCount, lastShotDrop, lastShotRecoverS,
                lastShotOvershoot);
  if (!mqttClient.connected()) return;

  JSON_DOC(doc, 512);
  doc["Shot"] = shotCount;
  doc["Uptime"] = shotStartMs / 1000;
  doc["Setpoint"] = r2(settings.setpoint);
  doc["StartTemp"] = r2(shotStartTemp);
  doc["MinTemp"] = r2(shotMinTemp);
  doc["Drop"] = r2(lastShotDrop);
  doc["RecoverS"] = r2(lastShotRecoverS);
  doc["Overshoot"] = r2(lastShotOvershoot);
  doc["Boosted"] = shotBoosted;
  doc["BoostS"] = r2(shotBoostMs / 1000.0f);
  char buf[384];
  serializeJson(doc, buf, sizeof(buf));
  mqttClient.publish(SHOT_TOPIC, buf);
}

void startShot(uint32_t nowMs, float t) {
  if (shotActive) publishShot();  // previous shot was in its overshoot window
  shotActive = true;
  shotStartedOnce = true;
  shotRecovered = false;
  shotBoosted = false;
  shotBoostMs = 0;
  shotStartMs = nowMs;
  shotStartTemp = t;
  shotMinTemp = t;
  shotMaxAfter = t;
}

void trackShot(uint32_t nowMs, float t) {
  if (!shotActive) return;
  if (mode == MODE_STEAM || mode == MODE_AUTOTUNE || mode == MODE_FAULT) {
    shotActive = false;  // interrupted, don't report
    return;
  }

  if (!shotRecovered) {
    if (t < shotMinTemp) shotMinTemp = t;
    if (mode != MODE_BOOST && nowMs - shotStartMs >= 5000 && slopeFps >= 0 &&
        t >= settings.setpoint - SHOT_RECOVERED_BAND_F) {
      shotRecovered = true;
      shotRecoveredMs = nowMs;
      shotMaxAfter = t;
    } else if (nowMs - shotStartMs >= SHOT_TIMEOUT_MS) {
      publishShot();
    }
  } else {
    if (t > shotMaxAfter) shotMaxAfter = t;
    if (nowMs - shotRecoveredMs >= SHOT_OVERSHOOT_WINDOW_MS) publishShot();
  }
}

void checkRunaway(uint32_t nowMs, float t) {
  if (duty < RUNAWAY_DUTY) {
    runawayTracking = false;
    return;
  }
  if (!runawayTracking) {
    runawayTracking = true;
    runawayStartMs = nowMs;
    runawayStartTemp = t;
    return;
  }
  if (nowMs - runawayStartMs >= RUNAWAY_WINDOW_MS) {
    if (t - runawayStartTemp < RUNAWAY_MIN_RISE_F) {
      runawayTracking = false;
      latchFault("heater on but temperature not rising (sensor detached?)");
    } else {
      runawayStartMs = nowMs;
      runawayStartTemp = t;
    }
  }
}

void noteFirstReading(float t) {
  warmStart = t >= settings.setpoint - WARM_START_MARGIN_F;
}

uint32_t warmupRemainingS() {
  if (warmStart || warmupDone) return 0;
  const uint32_t warmupMs = settings.warmupMin * 60000UL;
  const uint32_t up = millis();
  if (up >= warmupMs) {
    warmupDone = true;
    return 0;
  }
  return (warmupMs - up) / 1000;
}

void updateReady(uint32_t nowMs, float t) {
  if (mode == MODE_PID && fabsf(t - settings.setpoint) <= READY_BAND_F) {
    if (!inBand) {
      inBand = true;
      inBandSinceMs = nowMs;
    }
    ready = nowMs - inBandSinceMs >= READY_HOLD_MS && warmupRemainingS() == 0;
  } else {
    inBand = false;
    ready = false;
  }
}

// ---------------------------------------------------------------------------
// Control tick (every SAMPLE_MS)
// ---------------------------------------------------------------------------
void controlTick(uint32_t nowMs) {
  // Timers that must run even if the sensor read fails
  if (mode == MODE_STEAM && nowMs - steamStartMs >= steamDurationMs) {
    endSteam(nowMs);
  }
  updatePumpSense();

  float t;
  if (!readSensor(t)) {
    if (sensorFaultCount < 255) sensorFaultCount++;
    duty = 0;
    setHeater(false);
    if (sensorFaulted()) {
      // updateReady() isn't reached while the sensor is down
      inBand = false;
      ready = false;
      if (mode == MODE_AUTOTUNE) {
        autotune.cancel();
        mode = MODE_PID;
      }
    }
    return;
  }

  const bool recovering = !haveTemp || sensorFaulted();
  if (!haveTemp) noteFirstReading(t);
  sensorFaultCount = 0;
  tempActual = t;
  haveTemp = true;
  pushHistory(nowMs, t);
  slopeFps = computeSlope();

  if (recovering && (mode == MODE_PID || mode == MODE_BOOST)) {
    resumePid(nowMs, 0);
  }

  switch (mode) {
    case MODE_FAULT:
      duty = 0;
      break;

    case MODE_STEAM:
      duty = steamDuty(t);
      break;

    case MODE_AUTOTUNE:
      duty = autotune.update(t, nowMs);
      if (autotune.state() == RelayAutotune::DONE) {
        Settings next = settings;
        next.kp = autotune.kp();
        next.ki = autotune.ki();
        next.kd = autotune.kd();
        if (settingsValid(next)) {
          settings = next;
          applyTunings();
          Serial.printf("Autotune done: Ku=%.3f Pu=%.1fs Kp=%.3f Ki=%.4f Kd=%.3f\n",
                        autotune.ku(), autotune.pu(), settings.kp, settings.ki,
                        settings.kd);
        } else {
          Serial.println("Autotune result out of range, discarded");
        }
        resumePid(nowMs, autotune.baseOutput());
      } else if (autotune.state() != RelayAutotune::RUNNING) {
        Serial.println("Autotune failed");
        resumePid(nowMs, autotune.baseOutput());
      }
      break;

    case MODE_BOOST:
      // End after boostMs, or once the boiler is rising fast enough to reach
      // the setpoint on the element's stored heat
      if (nowMs - boostStartMs >= settings.boostMs ||
          (slopeFps > 0 &&
           t + slopeFps * BOOST_ANTICIPATION_S >= settings.setpoint)) {
        shotBoostMs = nowMs - boostStartMs;
        resumePid(nowMs, boostSavedOutput);
        duty = boostSavedOutput;
      } else {
        duty = 100;
      }
      break;

    case MODE_PID:
      if (shotStarting(nowMs, t)) {
        startShot(nowMs, t);
        Serial.println("Shot detected");
        if (settings.boostEnabled && settings.boostMs > 0) {
          boostSavedOutput = pid.output();
          boostStartMs = nowMs;
          shotBoosted = true;
          mode = MODE_BOOST;
          duty = 100;
          break;
        }
      }
      {
        const float dt = (nowMs - lastPidMs) / 1000.0f;
        lastPidMs = nowMs;
        if (dt > 5.0f) {
          // Long gap (e.g. blocked on network): restart rather than integrate
          pid.reset(settings.setpoint, t, pid.output());
          duty = pid.output();
        } else {
          duty = pid.compute(settings.setpoint, t, dt);
        }
      }
      break;
  }

  if (t >= MAX_BOILER_TEMP_F) duty = 0;

  checkRunaway(nowMs, t);
  trackShot(nowMs, t);
  updateReady(nowMs, t);
}

// ---------------------------------------------------------------------------
// Status JSON
// ---------------------------------------------------------------------------
const char *buildStatusJson() {
  JSON_DOC(doc, 1536);
  doc["Version"] = FIRMWARE_VERSION;
  doc["Uptime"] = millis() / 1000;
  doc["Mode"] = modeName();
  doc["Setpoint"] = r2(activeSetpoint());
  doc["BrewSetpoint"] = r2(settings.setpoint);
  doc["ActualTemp"] = r2(tempActual);
  doc["Slope"] = r2(slopeFps);
  doc["Output"] = r2(duty);
  doc["Heater"] = heaterOn;
  doc["P"] = r2(pid.pTerm());
  doc["I"] = r2(pid.iTerm());
  doc["D"] = r2(pid.dTerm());
  doc["Kp"] = settings.kp;
  doc["Ki"] = settings.ki;
  doc["Kd"] = settings.kd;
  doc["Beta"] = settings.beta;
  doc["BoostEnabled"] = settings.boostEnabled == 1;
  doc["BoostSlope"] = settings.boostSlope;
  doc["BoostMs"] = settings.boostMs;
  doc["Ready"] = ready;
  doc["WarmupRemaining"] = warmupRemainingS();
  doc["WarmupMin"] = settings.warmupMin;
  doc["SteamSetpoint"] = r2(settings.steamSetpoint);
  doc["SteamTime"] = settings.steamSeconds;
  doc["Shots"] = shotCount;
  if (shotCount > 0) {
    doc["LastShotDrop"] = r2(lastShotDrop);
    doc["LastShotRecoverS"] = r2(lastShotRecoverS);
    doc["LastShotOvershoot"] = r2(lastShotOvershoot);
  }
  doc["SensorFault"] = sensorFaulted() ? lastFaultCode : 0;
  doc["Fault"] = faultReason;
  doc["autotuning"] = mode == MODE_AUTOTUNE;
  doc["TuneState"] = tuneStateName();
  if (autotune.state() == RelayAutotune::RUNNING) {
    doc["TuneCycles"] = autotune.cyclesMeasured();
  }
  if (autotune.state() == RelayAutotune::DONE) {
    doc["TuneKu"] = autotune.ku();
    doc["TunePu"] = autotune.pu();
  }
  if (mode == MODE_STEAM) {
    const uint32_t elapsed = millis() - steamStartMs;
    doc["SteamRemaining"] =
        elapsed < steamDurationMs ? (steamDurationMs - elapsed) / 1000 : 0;
  }
  doc["LoopMaxMs"] = loopMaxReportedMs;
  doc["Rssi"] = WiFi.RSSI();
  doc["Settings"] = settingsSource;

  serializeJson(doc, jsonBuf, sizeof(jsonBuf));
  return jsonBuf;
}

// ---------------------------------------------------------------------------
// HTTP
// ---------------------------------------------------------------------------
// Returns 0 if the arg is absent, 1 if parsed into `out`, -1 if invalid (and
// appends an explanation to `msg`).
int parseArg(const char *name, float lo, float hi, float &out, String &msg) {
  if (!server.hasArg(name)) return 0;
  const String v = server.arg(name);
  if (!parseFloat(v, lo, hi, out)) {
    msg += String(name) + ": '" + v + "' is invalid (allowed " + String(lo) +
           " .. " + String(hi) + ")\n";
    return -1;
  }
  return 1;
}

void handleRoot() {
  String s = "Gaggia PID " FIRMWARE_VERSION "\n\n";
  s += "GET  /json\n";
  s += "POST /set            setpoint kp ki kd beta boost boostslope boostms "
       "warmup steamsetpoint steamtime\n";
  s += "POST /save\n";
  s += "POST /steam          [setpoint] [duration] | cancel\n";
  s += "POST /autotunestart  step noise\n";
  s += "POST /autotunestop\n";
  s += "POST /reset          clear a latched fault\n";
#ifdef OTA_PASSWORD
  s += "GET/POST /update     firmware upload (user admin, OTA_PASSWORD)\n";
#endif
  server.send(200, "text/plain", s);
}

void handleJSON() {
  server.send(200, "application/json", buildStatusJson());
}

void handleSetvals() {
  Settings next = settings;
  String err;
  int parsed = 0;
  bool bad = false;
  float f;
  int r;

  if ((r = parseArg("setpoint", BREW_SETPOINT_MIN_F, BREW_SETPOINT_MAX_F, f,
                    err)) > 0) {
    next.setpoint = f;
  }
  bad |= r < 0;
  parsed += r > 0;

  if ((r = parseArg("kp", 0, KP_MAX, f, err)) > 0) next.kp = f;
  bad |= r < 0;
  parsed += r > 0;

  if ((r = parseArg("ki", 0, KI_MAX, f, err)) > 0) next.ki = f;
  bad |= r < 0;
  parsed += r > 0;

  if ((r = parseArg("kd", 0, KD_MAX, f, err)) > 0) next.kd = f;
  bad |= r < 0;
  parsed += r > 0;

  if ((r = parseArg("beta", 0, 1, f, err)) > 0) next.beta = f;
  bad |= r < 0;
  parsed += r > 0;

  if ((r = parseArg("boost", 0, 1, f, err)) > 0) {
    next.boostEnabled = f >= 0.5f ? 1 : 0;
  }
  bad |= r < 0;
  parsed += r > 0;

  if ((r = parseArg("boostslope", 0.05f, 10.0f, f, err)) > 0) {
    next.boostSlope = f;
  }
  bad |= r < 0;
  parsed += r > 0;

  if ((r = parseArg("boostms", 0, 60000, f, err)) > 0) {
    next.boostMs = (uint32_t)f;
  }
  bad |= r < 0;
  parsed += r > 0;

  if ((r = parseArg("warmup", 0, 60, f, err)) > 0) {
    next.warmupMin = (uint32_t)f;
  }
  bad |= r < 0;
  parsed += r > 0;

  if ((r = parseArg("steamsetpoint", 1, STEAM_SETPOINT_MAX_F, f, err)) > 0) {
    next.steamSetpoint = f;
  }
  bad |= r < 0;
  parsed += r > 0;

  if ((r = parseArg("steamtime", 1, STEAM_DURATION_MAX_S, f, err)) > 0) {
    next.steamSeconds = (uint32_t)f;
  }
  bad |= r < 0;
  parsed += r > 0;

  if (bad) {
    server.send(400, "text/plain", err + "Nothing was changed.\n");
    return;
  }
  if (parsed == 0) {
    server.send(400, "text/plain", "No recognised parameters.\n");
    return;
  }

  applySettings(next);

  String msg = "Applied (POST /save to persist):\n";
  msg += "setpoint=" + String(settings.setpoint, 2) + "\n";
  msg += "kp=" + String(settings.kp, 4) + " ki=" + String(settings.ki, 4) +
         " kd=" + String(settings.kd, 4) + " beta=" + String(settings.beta, 2) +
         "\n";
  msg += "boost=" + String(settings.boostEnabled) +
         " boostslope=" + String(settings.boostSlope, 2) +
         " boostms=" + String(settings.boostMs) +
         " warmup=" + String(settings.warmupMin) + "\n";
  msg += "steamsetpoint=" + String(settings.steamSetpoint, 1) +
         " steamtime=" + String(settings.steamSeconds) + "\n";
  server.send(200, "text/plain", msg);
}

void handleSave() {
  saveSettings();
  server.send(200, "text/plain", "Wrote settings to EEPROM.\n");
}

// Starts a temporary steam cycle (setpoint and duration in s default to the
// saved steam settings); cancel ends it
void handleSteam() {
  if (server.hasArg("cancel")) {
    endSteam(millis());
    server.send(200, "text/plain", "Steam cancelled.\n");
    return;
  }
  if (mode == MODE_FAULT) {
    server.send(409, "text/plain", "Latched fault, POST /reset first.\n");
    return;
  }
  String err;
  float target = settings.steamSetpoint;
  float durationS = settings.steamSeconds;
  // Parse both so every problem is reported
  const int rTarget = parseArg("setpoint", 1, STEAM_SETPOINT_MAX_F, target, err);
  const int rDuration =
      parseArg("duration", 0.1f, STEAM_DURATION_MAX_S, durationS, err);
  if (rTarget < 0 || rDuration < 0) {
    server.send(400, "text/plain", err);
    return;
  }

  startSteam(target, (uint32_t)(durationS * 1000.0f));
  server.send(200, "text/plain",
              "Steam setpoint: " + String(target, 1) +
                  "\nSteam duration: " + String(durationS, 1) + "s\n");
}

void handleAutotuneStart() {
  if (mode != MODE_PID || !haveTemp || sensorFaulted()) {
    server.send(409, "text/plain",
                "Autotune can only start from normal PID mode.\n");
    return;
  }

  String err;
  float step = 25, noise = 0.5f;
  const int rStep = parseArg("step", 5, 100, step, err);
  const int rNoise = parseArg("noise", 0.1f, 10, noise, err);
  if (rStep < 0 || rNoise < 0) {
    server.send(400, "text/plain", err);
    return;
  }

  autotune.start(settings.setpoint, pid.output(), step, noise, millis());
  mode = MODE_AUTOTUNE;

  server.send(200, "text/plain",
              "Autotune started around " + String(settings.setpoint, 1) +
                  "F: duty " + String(pid.output(), 1) + "% +/- " +
                  String(step, 1) + ", hysteresis " + String(noise, 2) +
                  "F.\nStart from steady state for best results. Gains are "
                  "applied when done; POST /save to keep them.\n");
}

void handleAutotuneStop() {
  if (mode == MODE_AUTOTUNE) {
    autotune.cancel();
    resumePid(millis(), autotune.baseOutput());
  }
  server.send(200, "text/plain", "Autotune stopped.\n");
}

void handleReset() {
  if (mode == MODE_FAULT) {
    faultReason = "";
    resumePid(millis(), 0);
    server.send(200, "text/plain", "Fault cleared.\n");
  } else {
    server.send(200, "text/plain", "No latched fault.\n");
  }
}

void handleNotFound() { server.send(404, "text/plain", "Not found\n"); }

// ---------------------------------------------------------------------------
// Home Assistant MQTT discovery and commands
// ---------------------------------------------------------------------------
const char *UNIT_F = "\u00b0F";

// Read-only entities, all taken from the status topic except where noted
struct HaEntity {
  const char *component;      // "sensor" or "binary_sensor"
  const char *id;             // object id, unique within this device
  const char *name;           // entity id becomes <component>.espresso_<name>
  const char *valueTemplate;
  const char *deviceClass;    // optional
  const char *unit;           // optional
  const char *stateClass;     // optional
  const char *icon;           // optional
  int precision;              // suggested display precision, -1 for none
  bool diagnostic;
  bool fromShot;  // state from espresso/shot, with its fields as attributes
};

const HaEntity HA_ENTITIES[] = {
    {"sensor", "temperature", "Boiler temperature",
     "{{ value_json.ActualTemp }}", "temperature", UNIT_F, "measurement",
     nullptr, 1, false, false},
    // Active setpoint: the steam target while steaming
    {"sensor", "setpoint", "Setpoint", "{{ value_json.Setpoint }}",
     "temperature", UNIT_F, nullptr, nullptr, 1, false, false},
    {"sensor", "heater_output", "Heater output", "{{ value_json.Output }}",
     nullptr, "%", "measurement", "mdi:fire", 0, false, false},
    {"sensor", "mode", "Mode", "{{ value_json.Mode }}", nullptr, nullptr,
     nullptr, "mdi:state-machine", -1, false, false},
    {"binary_sensor", "ready", "Ready",
     "{{ 'ON' if value_json.Ready else 'OFF' }}", nullptr, nullptr, nullptr,
     "mdi:coffee", -1, false, false},
    {"sensor", "shots", "Shots", "{{ value_json.Shots }}", nullptr, nullptr,
     "total_increasing", "mdi:coffee-outline", 0, false, false},
    {"sensor", "last_shot_drop", "Last shot drop", "{{ value_json.Drop }}",
     nullptr, UNIT_F, nullptr, "mdi:thermometer-minus", 1, false, true},
    {"sensor", "uptime", "Uptime", "{{ (value_json.Uptime / 60) | round(0) }}",
     "duration", "min", nullptr, nullptr, 0, true, false},
    {"sensor", "wifi_signal", "WiFi signal", "{{ value_json.Rssi }}",
     "signal_strength", "dBm", "measurement", nullptr, 0, true, false},
    {"sensor", "fault", "Fault",
     "{{ value_json.Fault if value_json.Fault else 'none' }}", nullptr, nullptr,
     nullptr, "mdi:alert-circle", -1, true, false},
};

// Fields shared by every entity, including the device they belong to
void haCommon(JsonDocument &doc, const char *id, const char *name,
              const char *stateTopic, const char *valueTemplate) {
  char uniqueId[48];
  snprintf(uniqueId, sizeof(uniqueId), "%s_%s", DEVICE_NAME, id);
  doc["name"] = name;
  doc["unique_id"] = uniqueId;
  doc["state_topic"] = stateTopic;
  doc["value_template"] = valueTemplate;
  doc["availability_topic"] = AVAIL_TOPIC;
  doc["device"]["identifiers"][0] = DEVICE_NAME;
  doc["device"]["name"] = "Espresso";
  doc["device"]["model"] = "Gaggia Classic PID";
  doc["device"]["sw_version"] = FIRMWARE_VERSION;
  doc["device"]["configuration_url"] =
      String("http://") + WiFi.localIP().toString() + "/";
}

void haPublish(JsonDocument &doc, const char *component, const char *id) {
  char topic[96];
  snprintf(topic, sizeof(topic), "%s/%s/%s/%s/config", DISCOVERY_PREFIX,
           component, DEVICE_NAME, id);
  // jsonBuf is free here: status is built and published later in loop()
  if (measureJson(doc) >= sizeof(jsonBuf)) {
    Serial.printf("Discovery config for %s too large\n", id);
    return;
  }
  serializeJson(doc, jsonBuf, sizeof(jsonBuf));
  // Retained, so Home Assistant finds the entities after it restarts
  mqttClient.publish(topic, jsonBuf, true, 1);
}

void publishDiscovery() {
  for (const HaEntity &e : HA_ENTITIES) {
    JSON_DOC(doc, 1024);
    haCommon(doc, e.id, e.name, e.fromShot ? SHOT_TOPIC : STATUS_TOPIC,
             e.valueTemplate);
    if (e.fromShot) doc["json_attributes_topic"] = SHOT_TOPIC;
    if (e.deviceClass) doc["device_class"] = e.deviceClass;
    if (e.unit) doc["unit_of_measurement"] = e.unit;
    if (e.stateClass) doc["state_class"] = e.stateClass;
    if (e.icon) doc["icon"] = e.icon;
    if (e.precision >= 0) doc["suggested_display_precision"] = e.precision;
    if (e.diagnostic) doc["entity_category"] = "diagnostic";
    haPublish(doc, e.component, e.id);
  }

  {
    JSON_DOC(doc, 1024);
    haCommon(doc, "brew_setpoint", "Brew setpoint", STATUS_TOPIC,
             "{{ value_json.BrewSetpoint }}");
    doc["command_topic"] = SETPOINT_COMMAND_TOPIC;
    doc["min"] = HA_SETPOINT_MIN_F;
    doc["max"] = BREW_SETPOINT_MAX_F;
    doc["step"] = 0.5f;
    doc["mode"] = "box";
    doc["device_class"] = "temperature";
    doc["unit_of_measurement"] = UNIT_F;
    haPublish(doc, "number", "brew_setpoint");
  }

  {
    // On starts a steam cycle with the saved steam settings, off cancels it
    JSON_DOC(doc, 1024);
    haCommon(doc, "steam", "Steam", STATUS_TOPIC,
             "{{ 'ON' if value_json.Mode == 'steam' else 'OFF' }}");
    doc["command_topic"] = STEAM_COMMAND_TOPIC;
    doc["icon"] = "mdi:kettle-steam";
    haPublish(doc, "switch", "steam");
  }
}

void onMqttMessage(String &topic, String &payload) {
  payload.trim();
  if (topic == SETPOINT_COMMAND_TOPIC) {
    float f;
    if (!parseFloat(payload, BREW_SETPOINT_MIN_F, BREW_SETPOINT_MAX_F, f)) {
      Serial.println("Ignoring invalid setpoint from MQTT");
      return;
    }
    if (f == settings.setpoint) return;
    Settings next = settings;
    next.setpoint = f;
    applySettings(next);
    // Saved straight away (unlike /set): a Home Assistant control is expected
    // to survive the machine being switched off. This also saves any other
    // unsaved /set changes.
    saveSettings();
    Serial.printf("Setpoint %.1fF from MQTT (saved)\n", f);
  } else if (topic == STEAM_COMMAND_TOPIC) {
    if (payload == "ON") {
      if (mode == MODE_FAULT) {
        Serial.println("Steam refused: latched fault");
        return;
      }
      startSteam(settings.steamSetpoint, settings.steamSeconds * 1000UL);
    } else if (payload == "OFF") {
      endSteam(millis());
    }
  }
}

// ---------------------------------------------------------------------------
// Network
// ---------------------------------------------------------------------------
bool mqttConfigured() {
#ifdef MQTT_HOST
  return strlen(MQTT_HOST) > 0;
#else
  return false;
#endif
}

void serviceMqtt(uint32_t nowMs) {
  if (!mqttConfigured()) return;

  if (mqttClient.connected()) {
    mqttClient.loop();
    return;
  }

  if (mqttAttempted && nowMs - mqttLastAttemptMs < mqttBackoffMs) return;
  mqttAttempted = true;
  mqttLastAttemptMs = nowMs;

#if defined(MQTT_USER) && defined(MQTT_PASSWORD)
  const bool ok = mqttClient.connect(DEVICE_NAME, MQTT_USER, MQTT_PASSWORD);
#else
  const bool ok = mqttClient.connect(DEVICE_NAME);
#endif

  if (ok) {
    Serial.println("MQTT connected");
    mqttClient.publish(AVAIL_TOPIC, "online", true, 1);
    // Clean session: subscriptions don't survive a reconnect
    mqttClient.subscribe(COMMAND_TOPICS);
    publishDiscovery();
    mqttBackoffMs = MQTT_BACKOFF_MIN_MS;
  } else {
    Serial.printf("MQTT connect failed, retry in %lus\n",
                  (unsigned long)(mqttBackoffMs / 1000));
    mqttBackoffMs = mqttBackoffMs * 2 > MQTT_BACKOFF_MAX_MS
                        ? MQTT_BACKOFF_MAX_MS
                        : mqttBackoffMs * 2;
  }
}

void serviceNetwork(uint32_t nowMs) {
  const bool connected = WiFi.status() == WL_CONNECTED;

  if (connected && !wifiWasConnected) {
    Serial.print("WiFi connected, IP ");
    Serial.println(WiFi.localIP());
    if (!mdnsStarted) {
      mdnsStarted = MDNS.begin(DEVICE_NAME);
      if (mdnsStarted) MDNS.addService("http", "tcp", 80);
    }
    // Try MQTT straight away after (re)connecting
    mqttAttempted = false;
    mqttBackoffMs = MQTT_BACKOFF_MIN_MS;
  } else if (!connected && wifiWasConnected) {
    Serial.println("WiFi disconnected");
  }
  wifiWasConnected = connected;

  if (!connected) return;
  if (mdnsStarted) MDNS.update();
  serviceMqtt(nowMs);
}

// ---------------------------------------------------------------------------
// Setup / loop
// ---------------------------------------------------------------------------
void setup() {
  // Heater off before anything else
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW);
  heaterOn = false;

  Serial.begin(115200);
  Serial.println();
  Serial.println("Gaggia PID " FIRMWARE_VERSION " starting");

#if BREW_SENSE_PIN >= 0
  pinMode(BREW_SENSE_PIN, INPUT_PULLUP);
  pumpWasOn = digitalRead(BREW_SENSE_PIN) == LOW;
#endif

  thermo.begin(MAX31865_3WIRE);

  loadSettings();
  pid.setOutputLimits(0, 100);
  pid.setDerivativeFilter(D_FILTER_TAU_S);
  applyTunings();

  // Take a reading before the PID starts so the first step has no kick
  float t;
  if (readSensor(t)) {
    noteFirstReading(t);
    tempActual = t;
    haveTemp = true;
    pushHistory(millis(), t);
  }
  const uint32_t nowMs = millis();
  resumePid(nowMs, 0);
  lastSampleMs = nowMs;
  windowStartMs = nowMs;

  // Network is started but never waited on: the boiler is controlled whether
  // or not WiFi/MQTT are available.
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.hostname(DEVICE_NAME);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  server.on("/", handleRoot);
  server.on("/json", handleJSON);
  server.on("/set", HTTP_POST, handleSetvals);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/steam", HTTP_POST, handleSteam);
  server.on("/autotunestart", HTTP_POST, handleAutotuneStart);
  server.on("/autotunestop", HTTP_POST, handleAutotuneStop);
  server.on("/reset", HTTP_POST, handleReset);
  server.onNotFound(handleNotFound);
#ifdef OTA_PASSWORD
  // Firmware upload over HTTP. Only needs this device to be reachable, unlike
  // ArduinoOTA, which needs mDNS discovery and a connection back to the
  // uploading machine. The device reboots into the new image when it
  // completes.
  httpUpdater.setup(&server, "/update", "admin", OTA_PASSWORD);
  // The whole upload is read inside a single handleClient() call, so the
  // control loop is blocked for its duration and the SSR would hold its last
  // state. Switch the heater off before the body is read. This has to be a
  // request hook: Update.onProgress() is never called, because the updater
  // writes with Update.write(), which doesn't report progress.
  server.addHook([](const String &method, const String &url, WiFiClient *,
                    ESP8266WebServer::ContentTypeFunction) {
    if (method == "POST" && url == "/update") {
      duty = 0;
      setHeater(false);
    }
    return ESP8266WebServer::CLIENT_REQUEST_CAN_CONTINUE;
  });
#else
  Serial.println("OTA_PASSWORD not set, firmware upload disabled");
#endif
  server.begin();

  if (mqttConfigured()) {
    // Bound blocking connect/DNS time so the control loop isn't stalled long
    net.setTimeout(1000);
#ifdef MQTT_HOST
    mqttClient.begin(MQTT_HOST, MQTT_PORT, net);
#endif
    mqttClient.setWill(AVAIL_TOPIC, "offline", true, 1);
    mqttClient.onMessage(onMqttMessage);
    mqttClient.setOptions(10, true, 1000);
  }

  Serial.printf("Setpoint %.1fF, Kp=%.3f Ki=%.4f Kd=%.3f beta=%.2f (%s)\n",
                settings.setpoint, settings.kp, settings.ki, settings.kd,
                settings.beta, settingsSource);
}

void loop() {
  const uint32_t loopStart = millis();

  if (loopStart - lastSampleMs >= SAMPLE_MS) {
    lastSampleMs = loopStart;
    controlTick(loopStart);
  }

  driveHeater(millis());
  server.handleClient();
  serviceNetwork(millis());

  const uint32_t nowMs = millis();
  if (nowMs - lastStatusMs >= STATUS_INTERVAL_MS) {
    lastStatusMs = nowMs;
    loopMaxReportedMs = loopMaxMs;
    loopMaxMs = 0;
    if (mqttClient.connected()) {
      mqttClient.publish(STATUS_TOPIC, buildStatusJson());
    }
  }

  const uint32_t loopMs = millis() - loopStart;
  if (loopMs > loopMaxMs) loopMaxMs = loopMs;

  delay(1);
}
