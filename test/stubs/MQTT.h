#pragma once
#include <utility>
#include <vector>

#include "ESP8266WiFi.h"
// Every publish is recorded so tests can inspect it
extern std::vector<std::pair<std::string, std::string>> g_published;
extern std::vector<std::string> g_retained;  // topics published retained
struct MQTTClient {
  bool isConnected = false;
  MQTTClient(int) {}
  void begin(const char *, int, WiFiClient &) {}
  void setWill(const char *, const char *, bool, int) {}
  void setOptions(int, bool, int) {}
  bool connect(const char *) { return isConnected = true; }
  bool connect(const char *, const char *, const char *) { return isConnected = true; }
  bool connected() { return isConnected; }
  bool loop() { return true; }
  void (*callback)(String &, String &) = nullptr;
  void onMessage(void (*cb)(String &, String &)) { callback = cb; }
  std::vector<std::string> subscriptions;
  bool subscribe(const char *t) { subscriptions.push_back(t); return true; }
  // Test helper: deliver a message as the broker would
  void deliver(const char *t, const char *p) {
    String topic(t), payload(p);
    if (callback) callback(topic, payload);
  }
  bool publish(const char *t, const char *p, bool retained = false, int = 0) {
    g_published.emplace_back(t, p);
    if (retained) g_retained.push_back(t);
    return true;
  }
};
