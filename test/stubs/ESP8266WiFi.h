#pragma once
#include "Arduino.h"
enum { WL_CONNECTED = 3, WIFI_STA = 1 };
struct WiFiStub {
  int status() { return WL_CONNECTED; }
  const char *localIP() { return "192.168.3.200"; }
  int RSSI() { return -60; }
  void persistent(bool) {} void mode(int) {} void hostname(const char *) {}
  void setAutoReconnect(bool) {} void begin(const char *, const char *) {}
};
extern WiFiStub WiFi;
struct WiFiClient { void setTimeout(unsigned long) {} };
