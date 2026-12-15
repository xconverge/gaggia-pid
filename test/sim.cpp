// Host-side simulation: the real project.ino compiled against stub libraries,
// driving a simple thermal model of a Gaggia Classic boiler.
//
// Each scenario runs in its own process (the sketch uses globals):
//   make -C test            build and run all scenarios
//   test/build/sim <name>   run one
//
// The plant model is fitted to one real Gaggia Classic: a relay autotune
// (30 s period, Ku 6.0 between 0 and 30% duty), ~4.5% duty holding 216F, and
// a heat-up curve. Use it to catch logic regressions, not to pick final
// tuning values.

#include <algorithm>

#include "Arduino.h"
uint32_t g_millis = 0;
int g_relay = 0;
bool g_quiet = true;
bool g_pump = false;
uint8_t g_fault = 0;
SerialStub Serial;

#include "EEPROM.h"
EEPROMStub EEPROM;
#include "ESP8266WiFi.h"
WiFiStub WiFi;
#include "ESP8266mDNS.h"
MDNSStub MDNS;
#include "MQTT.h"
std::vector<std::pair<std::string, std::string>> g_published;
std::vector<std::string> g_retained;

#include "project.ino"

// ---------------------------------------------------------------------------
// Plant (deg C). The sensor sits on a small, fast part of the boiler (shell
// around the element) coupled to the slower bulk of water and aluminium,
// which loses heat to the group and the air. Drawn water cools the bulk.
//   element -> shell (sensor) -> bulk -> group
// ---------------------------------------------------------------------------
double Te = 17, Tb = 17, Tw = 17, Tg = 17, Ts = 17;
double flow = 0;           // g/s of 20 C water drawn through the boiler
// Share of the drawn water's cooling felt directly by the shell; with the
// rest of the model this matches a real 35 s water pull (6 F drop in 6 s)
double flowShell = 0.3;
double stuckSensorF = -1;  // > 0: sensor reads this instead (detached)
bool steamSwitch = false;  // physical steam switch: thermostat drives heater

void plantInit(double c) { Te = Tb = Tw = Tg = Ts = c; }

void plantStep(double dt) {
  double p = g_relay ? 1425 : 0;
  if (steamSwitch) p = Tb < 150 ? 1425 : 0;
  const double Ce = 100, Cb = 150, Cw = 2500, Cg = 1500;
  const double qeb = 40 * (Te - Tb), qbw = 40 * (Tb - Tw);
  const double qwg = 3 * (Tw - Tg);
  const double qba = 0.15 * (Tb - 17), qwa = 0.15 * (Tw - 17);
  const double qga = 0.6 * (Tg - 17);
  const double qflow = flow * 4.186 * (Tw - 20);
  Te += dt * (p - qeb) / Ce;
  Tb += dt * (qeb - qbw - qba - flowShell * qflow) / Cb;
  Tw += dt * (qbw - qwg - qwa - (1 - flowShell) * qflow) / Cw;
  Tg += dt * (qwg - qga) / Cg;
  Ts += dt * (Tb - Ts) / 2.0;  // sensor lag
}

void simAdvance(uint32_t ms) {
  for (uint32_t i = 0; i < ms; i++) plantStep(0.001);
  g_millis += ms;
}

uint16_t simReadRtd() {
  const double c = stuckSensorF > 0 ? (stuckSensorF - 32) * 5 / 9 : Ts;
  const double r = 100 * (1 + 3.9083e-3 * c - 5.775e-7 * c * c);
  return (uint16_t)(r / 430 * 32768 + (rand() % 3) - 1);
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
int failures = 0;

#define CHECK(cond, ...)                \
  do {                                  \
    const bool ok_ = (cond);            \
    printf(ok_ ? "  ok    " : "  FAIL  "); \
    printf(__VA_ARGS__);                \
    printf("\n");                       \
    if (!ok_) failures++;               \
  } while (0)

double minutes() { return g_millis / 60000.0; }

void runFor(double seconds, std::function<void()> each = nullptr) {
  const uint32_t end = g_millis + (uint32_t)(seconds * 1000);
  while (g_millis < end) {
    loop();
    if (each) each();
  }
}

bool runUntil(std::function<bool()> done, double maxSeconds) {
  const uint32_t end = g_millis + (uint32_t)(maxSeconds * 1000);
  while (g_millis < end) {
    loop();
    if (done()) return true;
  }
  return false;
}

void post(void (*handler)(), std::map<std::string, std::string> args) {
  server.args = args;
  handler();
  server.args.clear();
}

std::vector<std::string> published(const char *topic) {
  std::vector<std::string> out;
  for (auto &p : g_published)
    if (p.first == topic) out.push_back(p.second);
  return out;
}

double jsonNum(const std::string &json, const char *key) {
  const std::string k = std::string("\"") + key + "\":";
  const size_t i = json.find(k);
  return i == std::string::npos ? NAN : atof(json.c_str() + i + k.size());
}

bool jsonTrue(const std::string &json, const char *key) {
  return json.find(std::string("\"") + key + "\":true") != std::string::npos;
}

// Power on from cold and settle at the setpoint
void settle(double minutesTotal = 25) {
  runFor(minutesTotal * 60);
}

void pullShot(double seconds = 28, double gramsPerSecond = 6) {
  flow = gramsPerSecond;
  runFor(seconds);
  flow = 0;
}

// ---------------------------------------------------------------------------
// Scenarios
// ---------------------------------------------------------------------------
void scenarioSettings() {
  // v1 layout: four doubles (setpoint, kp, ki, kd) with the bad autotune gains
  const double v1[4] = {216, 68.02, 1.63, 710.95};
  memcpy(EEPROM.data, v1, sizeof(v1));
  setup();
  CHECK(strcmp(settingsSource, "defaults") == 0, "v1 EEPROM ignored (%s)",
        settingsSource);
  CHECK(settings.setpoint == 216 && settings.kp == 4.5f,
        "defaults loaded: sp=%.1f kp=%.2f", settings.setpoint, settings.kp);
  CHECK(pid.kp() == 4.5f && pid.ki() == 0.037f, "defaults applied to PID");

  post(handleSetvals, {{"kp", "abc"}, {"ki", "0.05"}});
  CHECK(server.lastCode == 400 && settings.ki == 0.037f,
        "invalid /set rejected without partial apply");
  post(handleSetvals, {{"warmup", "99"}});
  CHECK(server.lastCode == 400, "warmup out of range rejected");
  post(handleSetvals, {});
  CHECK(server.lastCode == 400, "empty /set rejected");

  post(handleSetvals, {{"kp", "6"}, {"ki", "0.05"}, {"beta", "0.2"}});
  CHECK(server.lastCode == 200, "valid /set accepted");
  CHECK(pid.kp() == 6 && pid.ki() == 0.05f && pid.beta() == 0.2f,
        "/set gains reach the PID (the v1 bug)");

  post(handleSave, {});
  loadSettings();
  CHECK(strcmp(settingsSource, "eeprom") == 0 && settings.ki == 0.05f,
        "saved settings reload from EEPROM");

  EEPROM.data[20] ^= 1;
  loadSettings();
  CHECK(strcmp(settingsSource, "defaults") == 0 && settings.ki == 0.037f,
        "corrupt EEPROM falls back to defaults");
}

void scenarioHeatup() {
  setup();
  double reachedMin = -1, maxAfter = 0;
  bool readyEarly = false;
  const double warmupS = settings.warmupMin * 60.0;
  runFor(warmupS - 6, [&] {
    if (reachedMin < 0 && tempActual >= settings.setpoint - 2) {
      reachedMin = minutes();
    }
    if (reachedMin > 0) maxAfter = fmax(maxAfter, tempActual);
    if (ready) readyEarly = true;
  });
  CHECK(reachedMin > 0 && reachedMin < 10, "within 2F of setpoint at %.1f min",
        reachedMin);
  CHECK(maxAfter < settings.setpoint + 1.5, "overshoot: max %.2fF", maxAfter);
  CHECK(!readyEarly, "not Ready during the %u min warm-up",
        settings.warmupMin);
  runFor(6);
  CHECK(warmupRemainingS() == 0, "warm-up finished at %.1f min", minutes());

  CHECK(runUntil([] { return ready; }, 120), "Ready at %.1f min", minutes());

  double lo = 999, hi = 0;
  runFor(120, [&] {
    lo = fmin(lo, tempActual);
    hi = fmax(hi, tempActual);
  });
  CHECK(hi - lo < 1.0, "steady band %.2f .. %.2f", lo, hi);
  CHECK(shotCount == 0 && published(SHOT_TOPIC).empty(),
        "no false shot detections");
  CHECK(!published(STATUS_TOPIC).empty() &&
            published(STATUS_TOPIC).back().find("\"Output\"") !=
                std::string::npos,
        "status published over MQTT with Output");
}

void scenarioWarmStart() {
  plantInit(95);  // machine was on recently
  setup();
  CHECK(warmStart, "hot boiler at power-on skips warm-up");
  CHECK(runUntil([] { return ready; }, 8 * 60), "Ready at %.1f min",
        minutes());
}

void scenarioShot(bool boost) {
  setup();
  if (boost) post(handleSetvals, {{"boost", "1"}});
  settle();
  const double before = tempActual;
  bool sawBoost = false;
  double lo = 999;
  flow = 6;
  runFor(28, [&] {
    sawBoost |= mode == MODE_BOOST;
    lo = fmin(lo, tempActual);
  });
  flow = 0;
  runFor(4 * 60, [&] {
    sawBoost |= mode == MODE_BOOST;
    lo = fmin(lo, tempActual);
  });

  CHECK(sawBoost == boost, "boost %s", boost ? "ran" : "stayed off");
  const auto shots = published(SHOT_TOPIC);
  CHECK(shots.size() == 1, "one shot event published (%zu)", shots.size());
  if (shots.empty()) return;
  const std::string &e = shots[0];
  printf("        %s\n", e.c_str());
  CHECK(jsonTrue(e, "Boosted") == boost, "event Boosted=%d", boost);
  CHECK(jsonNum(e, "Drop") > 5, "drop %.1fF (sensor %.1f -> %.1f)",
        jsonNum(e, "Drop"), before, lo);
  CHECK(jsonNum(e, "RecoverS") > 0 && jsonNum(e, "RecoverS") < 240,
        "recovered in %.0fs", jsonNum(e, "RecoverS"));
  CHECK(jsonNum(e, "Overshoot") < 8, "overshoot %.1fF",
        jsonNum(e, "Overshoot"));
  CHECK(mode == MODE_PID, "back to PID");
  CHECK(shotCount == 1 && lastShotDrop > 5, "/json shot fields updated");
}

// What happened on the real machine with boost on: the boost overshot while
// water was still flowing, the temperature fell again and each fall started
// another "shot" and boost, peaking ~18F over the setpoint
void scenarioFlush() {
  setup();
  post(handleSetvals, {{"boost", "1"}});
  settle();
  int boosts = 0;
  bool wasBoost = false;
  double peak = 0;
  flow = 6;
  runFor(35, [&] {
    if (mode == MODE_BOOST && !wasBoost) boosts++;
    wasBoost = mode == MODE_BOOST;
    peak = fmax(peak, tempActual);
  });
  flow = 0;
  runFor(5 * 60, [&] {
    if (mode == MODE_BOOST && !wasBoost) boosts++;
    wasBoost = mode == MODE_BOOST;
    peak = fmax(peak, tempActual);
  });
  CHECK(boosts == 1, "one boost for one pull (%d)", boosts);
  CHECK(published(SHOT_TOPIC).size() == 1, "one shot event (%zu)",
        published(SHOT_TOPIC).size());
  CHECK(peak < settings.setpoint + 5, "peak %.1fF", peak);
}

void scenarioBackToBack() {
  setup();
  settle();
  pullShot();
  runFor(60);
  pullShot();
  runFor(5 * 60);
  CHECK(published(SHOT_TOPIC).size() == 2, "two shot events (%zu)",
        published(SHOT_TOPIC).size());
}

void scenarioSteam() {
  setup();
  settle();

  post(handleSteam, {{"setpoint", "400"}, {"duration", "60"}});
  CHECK(server.lastCode == 400, "steam setpoint above max rejected");

  post(handleSteam, {{"setpoint", "295"}, {"duration", "240"}});
  CHECK(server.lastCode == 200 && mode == MODE_STEAM, "steam started");
  double lo = 999, hi = 0;
  bool reached = false;
  runFor(235, [&] {
    if (tempActual >= 285) reached = true;
    if (reached) {
      lo = fmin(lo, tempActual);
      hi = fmax(hi, tempActual);
    }
  });
  // The fast boiler keeps rising after the heater switches off; the limit is
  // the steam setpoint maximum (not yet measured on the real machine)
  CHECK(reached && lo > 280 && hi < STEAM_SETPOINT_MAX_F, "steam band %.1f .. %.1f",
        lo, hi);
  runFor(10);
  CHECK(mode == MODE_PID, "steam expired back to PID");

  post(handleSteam, {{"setpoint", "295"}, {"duration", "600"}});
  runFor(10);
  post(handleSteam, {{"cancel", "1"}});
  CHECK(mode == MODE_PID, "steam cancel");

  // Physical steam switch: controller should just watch, and the cool-down
  // should not register as a shot
  runFor(10 * 60);
  const uint32_t shotsBefore = shotCount;
  steamSwitch = true;
  double peak = 0;
  runFor(180, [&] { peak = fmax(peak, tempActual); });
  steamSwitch = false;
  runFor(15 * 60);
  CHECK(peak > 280, "physical steam peak %.1fF", peak);
  CHECK(shotCount == shotsBefore && mode == MODE_PID,
        "no shot/boost during steam cool-down");
}

void scenarioRunaway() {
  setup();
  settle();
  stuckSensorF = 150;  // sensor fell off the boiler
  const uint32_t start = g_millis;
  CHECK(runUntil([] { return mode == MODE_FAULT; }, 400),
        "runaway fault after %.0fs", (g_millis - start) / 1000.0);
  bool relayOn = false;
  runFor(60, [&] { relayOn |= g_relay != 0; });
  CHECK(!relayOn, "heater stays off while faulted");
  post(handleSteam, {{"setpoint", "295"}, {"duration", "60"}});
  CHECK(server.lastCode == 409, "steam refused while faulted");
  stuckSensorF = -1;
  post(handleReset, {});
  runFor(5);
  CHECK(mode == MODE_PID, "/reset clears the fault");
}

void scenarioSensorFault() {
  setup();
  post(handleSetvals, {{"warmup", "0"}});
  settle(12);
  CHECK(ready, "Ready before the fault");
  g_fault = 0x80;
  bool relayOn = false;
  runFor(5, [&] { relayOn |= g_relay != 0; });
  CHECK(!relayOn && strcmp(modeName(), "sensor_fault") == 0,
        "sensor fault: heater off, mode %s", modeName());
  CHECK(!ready && !jsonTrue(buildStatusJson(), "Ready"),
        "not Ready while the sensor is faulted");
  g_fault = 0;
  runFor(5);
  CHECK(mode == MODE_PID && !sensorFaulted(), "recovers when sensor does");
}

void scenarioAutotune() {
  setup();
  settle();
  post(handleAutotuneStart, {});
  CHECK(server.lastCode == 200 && mode == MODE_AUTOTUNE, "autotune started");
  const double start = minutes();
  runUntil([] { return mode != MODE_AUTOTUNE; }, 60 * 60);
  CHECK(autotune.state() == RelayAutotune::DONE, "autotune %s after %.1f min",
        tuneStateName(), minutes() - start);
  CHECK(settingsValid(settings) && pid.kp() == settings.kp,
        "gains applied: Kp=%.2f Ki=%.4f Kd=%.1f", settings.kp, settings.ki,
        settings.kd);
  runFor(10 * 60);
  double lo = 999, hi = 0;
  runFor(5 * 60, [&] {
    lo = fmin(lo, tempActual);
    hi = fmax(hi, tempActual);
  });
  CHECK(hi - lo < 1.0, "steady band with tuned gains %.2f .. %.2f", lo, hi);
}

// Request line arriving at the web server; returns false if no hook is set
bool request(const char *method, const char *url) {
  if (!server.hook) return false;
  server.hook(method, url, nullptr, nullptr);
  return true;
}

void scenarioOta() {
  setup();
  runUntil([] { return g_relay != 0; }, 30);
  CHECK(g_relay != 0, "heater on during heat-up");
  CHECK(request("GET", "/json") && g_relay != 0,
        "other requests leave the heater alone");
  request("GET", "/update");
  CHECK(g_relay != 0, "upload page leaves the heater alone");
  request("POST", "/update");
  CHECK(g_relay == 0 && duty == 0,
        "heater forced off before the upload body is read");
}

// Keys read by `value_json.<Key>` in a Home Assistant value template
std::vector<std::string> templateKeys(const std::string &config) {
  std::vector<std::string> keys;
  const std::string tag = "value_json.";
  for (size_t i = config.find(tag); i != std::string::npos;
       i = config.find(tag, i + 1)) {
    size_t j = i + tag.size();
    while (j < config.size() && isalnum((unsigned char)config[j])) j++;
    keys.push_back(config.substr(i + tag.size(), j - i - tag.size()));
  }
  return keys;
}

void scenarioHomeAssistant() {
  setup();
  runFor(3);
  auto configs = [] {
    std::vector<std::pair<std::string, std::string>> out;
    for (auto &p : g_published)
      if (p.first.rfind("homeassistant/", 0) == 0) out.push_back(p);
    return out;
  };
  const auto first = configs();
  CHECK(first.size() == 12, "%zu discovery configs published", first.size());
  CHECK(std::count(g_retained.begin(), g_retained.end(),
                   "homeassistant/sensor/espresso/temperature/config") == 1,
        "configs are retained");
  CHECK(mqttClient.subscriptions.size() == 1 &&
            mqttClient.subscriptions[0] == "espresso/set/+",
        "subscribed to command topics");

  // Every field a template reads must exist in what is published
  publishShot();
  const std::string status = published(STATUS_TOPIC).back();
  const std::string shot = published(SHOT_TOPIC).back();
  bool keysOk = true, shapeOk = true;
  size_t largest = 0;
  for (auto &c : first) {
    const std::string &cfg = c.second;
    largest = std::max(largest, cfg.size());
    const bool fromShot = cfg.find("\"state_topic\":\"espresso/shot\"") !=
                          std::string::npos;
    for (auto &k : templateKeys(cfg)) {
      if ((fromShot ? shot : status).find("\"" + k + "\":") ==
          std::string::npos) {
        printf("        %s: no %s field\n", c.first.c_str(), k.c_str());
        keysOk = false;
      }
    }
    shapeOk &= cfg.find("\"unique_id\":\"espresso_") != std::string::npos &&
               cfg.find("\"availability_topic\"") != std::string::npos &&
               cfg.find("\"identifiers\":[\"espresso\"]") != std::string::npos;
  }
  CHECK(keysOk, "template fields exist in the status/shot JSON");
  CHECK(shapeOk, "configs have unique_id, availability and device");
  CHECK(largest < 800, "largest config %zu bytes", largest);

  // Setpoint control
  mqttClient.deliver("espresso/set/setpoint", "abc");
  mqttClient.deliver("espresso/set/setpoint", "250");
  CHECK(settings.setpoint == 216 && strcmp(settingsSource, "defaults") == 0,
        "invalid setpoints ignored");
  mqttClient.deliver("espresso/set/setpoint", " 210.5 ");
  CHECK(settings.setpoint == 210.5f && strcmp(settingsSource, "eeprom") == 0,
        "setpoint applied and saved (%.1f, %s)", settings.setpoint,
        settingsSource);
  loadSettings();
  CHECK(settings.setpoint == 210.5f, "setpoint survives a reboot");
  runFor(2);
  CHECK(jsonNum(published(STATUS_TOPIC).back(), "BrewSetpoint") == 210.5,
        "status reports the new setpoint");

  // Steam switch
  post(handleSetvals, {{"steamsetpoint", "290"}, {"steamtime", "120"}});
  mqttClient.deliver("espresso/set/steam", "ON");
  CHECK(mode == MODE_STEAM && steamTarget == 290 && steamDurationMs == 120000,
        "steam on uses the saved steam settings");
  runFor(2);
  CHECK(published(STATUS_TOPIC).back().find("\"Mode\":\"steam\"") !=
            std::string::npos,
        "status shows steam (switch state)");
  mqttClient.deliver("espresso/set/steam", "OFF");
  CHECK(mode == MODE_PID, "steam off cancels");
  post(handleSteam, {});
  CHECK(server.lastCode == 200 && mode == MODE_STEAM && steamTarget == 290,
        "/steam without arguments uses the saved steam settings");
  post(handleSteam, {{"cancel", "1"}});

  // Broker connection lost: discovery is sent again on reconnect
  mqttClient.isConnected = false;
  mqttClient.subscriptions.clear();
  runFor(5);
  CHECK(configs().size() == 2 * first.size() &&
            mqttClient.subscriptions.size() == 1,
        "re-announced and re-subscribed after reconnect");
}

// Built with BREW_SENSE_PIN set: shots come from the pump input
void scenarioPump() {
  setup();
  post(handleSetvals, {{"boost", "1"}});
  settle();
  // Keep the pump on well past the boost and the boiler's recovery: one
  // shot, boosted once
  int boosts = 0;
  bool wasBoost = false;
  g_pump = true;
  flow = 6;
  runFor(30, [&] {
    if (mode == MODE_BOOST && !wasBoost) boosts++;
    wasBoost = mode == MODE_BOOST;
  });
  flow = 0;
  runFor(90, [&] {
    if (mode == MODE_BOOST && !wasBoost) boosts++;
    wasBoost = mode == MODE_BOOST;
  });
  g_pump = false;
  runFor(4 * 60);
  CHECK(boosts == 1, "one boost for one pump run (%d)", boosts);
  CHECK(published(SHOT_TOPIC).size() == 1, "one shot event (%zu)",
        published(SHOT_TOPIC).size());

  g_pump = true;
  flow = 6;
  runFor(28);
  flow = 0;
  g_pump = false;
  runFor(5 * 60);
  CHECK(published(SHOT_TOPIC).size() == 2, "next pump run is a new shot (%zu)",
        published(SHOT_TOPIC).size());
}

int main(int argc, char **argv) {
  srand(1);
  const std::string s = argc > 1 ? argv[1] : "";
  if (s == "settings") scenarioSettings();
  else if (s == "heatup") scenarioHeatup();
  else if (s == "warmstart") scenarioWarmStart();
  else if (s == "shot") scenarioShot(true);
  else if (s == "noboost") scenarioShot(false);
  else if (s == "backtoback") scenarioBackToBack();
  else if (s == "flush") scenarioFlush();
  else if (s == "steam") scenarioSteam();
  else if (s == "runaway") scenarioRunaway();
  else if (s == "sensorfault") scenarioSensorFault();
  else if (s == "autotune") scenarioAutotune();
  else if (s == "ota") scenarioOta();
  else if (s == "pump") scenarioPump();
  else if (s == "homeassistant") scenarioHomeAssistant();
  else {
    fprintf(stderr, "unknown scenario '%s'\n", s.c_str());
    return 2;
  }
  return failures ? 1 : 0;
}
