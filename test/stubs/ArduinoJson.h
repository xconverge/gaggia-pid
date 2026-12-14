#pragma once
#include "Arduino.h"
#define ARDUINOJSON_VERSION_MAJOR 7
struct JsonDocument {
  std::map<std::string, std::string> m;
  struct Ref {
    JsonDocument *d; std::string k;
    Ref &operator=(bool v) { d->m[k] = v ? "true" : "false"; return *this; }
    Ref &operator=(const char *v) { d->m[k] = std::string("\"") + v + "\""; return *this; }
    template <class T> Ref &operator=(T v) { d->m[k] = String((double)v, 4).s; return *this; }
  };
  Ref operator[](const char *k) { return Ref{this, k}; }
};
inline size_t serializeJson(JsonDocument &d, char *buf, size_t n) {
  std::string o = "{"; bool first = true;
  for (auto &kv : d.m) { if (!first) o += ","; first = false; o += "\"" + kv.first + "\":" + kv.second; }
  o += "}"; snprintf(buf, n, "%s", o.c_str()); return o.size();
}
