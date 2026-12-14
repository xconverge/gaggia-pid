#pragma once
#include "Arduino.h"
enum { HTTP_POST = 1 };
struct ESP8266WebServer {
  std::map<std::string, std::string> args;
  int lastCode = 0; std::string lastBody;
  ESP8266WebServer(int) {}
  void on(const char *, std::function<void()>) {}
  void on(const char *, int, std::function<void()>) {}
  void onNotFound(std::function<void()>) {}
  void begin() {} void handleClient() {}
  bool hasArg(const char *n) { return args.count(n); }
  String arg(const char *n) { return String(args[n]); }
  void send(int c, const char *, const String &b) { lastCode = c; lastBody = b.s; }
};
