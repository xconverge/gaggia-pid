#pragma once
// Minimal host-side stand-ins for the Arduino/ESP8266 APIs used by the
// sketch. Only what project.ino needs; behaviour is simplified.
#include <cctype>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdarg>
#include <cstddef>
#include <string>
#include <map>
#include <functional>
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define HEX 16
void simAdvance(uint32_t ms);
extern uint32_t g_millis;
extern int g_relay;
extern bool g_quiet;
extern bool g_pump;  // brew sense input active (pulls the pin LOW)
inline uint32_t millis() { return g_millis; }
inline void delay(unsigned long ms) { simAdvance(ms); }
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t pin, uint8_t v) { if (pin == 0) g_relay = v; }
inline int digitalRead(uint8_t) { return g_pump ? LOW : HIGH; }
class String {
 public:
  std::string s;
  String() {}
  String(const char *c) : s(c ? c : "") {}
  String(const std::string &x) : s(x) {}
  String(int v) : s(std::to_string(v)) {}
  String(unsigned v) : s(std::to_string(v)) {}
  String(long v) : s(std::to_string(v)) {}
  String(unsigned long v) : s(std::to_string(v)) {}
  String(float f, unsigned char d = 2) { char b[32]; snprintf(b, 32, "%.*f", d, f); s = b; }
  String(double f, unsigned char d = 2) { char b[32]; snprintf(b, 32, "%.*f", d, f); s = b; }
  void trim() { while (!s.empty() && isspace(s.back())) s.pop_back(); while (!s.empty() && isspace(s[0])) s.erase(0, 1); }
  unsigned length() const { return s.size(); }
  const char *c_str() const { return s.c_str(); }
  bool operator==(const char *o) const { return s == o; }
  String &operator+=(const String &o) { s += o.s; return *this; }
  String &operator+=(const char *o) { s += o; return *this; }
};
inline String operator+(const String &a, const String &b) { return String(a.s + b.s); }
inline String operator+(const char *a, const String &b) { return String(std::string(a) + b.s); }
inline String operator+(const String &a, const char *b) { return String(a.s + b); }
struct SerialStub {
  template <class T> void print(T v) { if (!g_quiet) printf("%s", String(v).c_str()); }
  void print(const char *v) { if (!g_quiet) printf("%s", v); }
  template <class T> void print(T v, int) { print(v); }
  template <class T> void println(T v) { print(v); if (!g_quiet) printf("\n"); }
  template <class T> void println(T v, int) { println(v); }
  void println() { if (!g_quiet) printf("\n"); }
  void begin(int) {}
  void printf(const char *f, ...) { if (g_quiet) return; va_list a; va_start(a, f); vprintf(f, a); va_end(a); }
};
extern SerialStub Serial;
