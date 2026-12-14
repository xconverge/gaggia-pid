#pragma once
#include <utility>
#include <vector>

#include "ESP8266WiFi.h"
// Every publish is recorded so tests can inspect it
extern std::vector<std::pair<std::string, std::string>> g_published;
struct MQTTClient {
  MQTTClient(int) {}
  void begin(const char *, int, WiFiClient &) {}
  void setWill(const char *, const char *, bool, int) {}
  void setOptions(int, bool, int) {}
  bool connect(const char *) { return true; }
  bool connect(const char *, const char *, const char *) { return true; }
  bool connected() { return true; }
  bool loop() { return true; }
  bool publish(const char *t, const char *p, bool = false, int = 0) {
    g_published.emplace_back(t, p);
    return true;
  }
};
