#pragma once
// Tiny JSON tree supporting the subset of the ArduinoJson 7 API the sketch
// uses: doc["a"] = v, doc["a"]["b"] = v, doc["a"][0] = v, serializeJson and
// measureJson. Numbers are written with 4 decimals.
#include <memory>
#include <vector>

#include "Arduino.h"
#define ARDUINOJSON_VERSION_MAJOR 7

struct JsonNode {
  enum Kind { NUL, SCALAR, OBJECT, ARRAY } kind = NUL;
  std::string scalar;  // already serialized
  std::vector<std::string> keys;
  std::vector<std::unique_ptr<JsonNode>> vals;

  void reset(Kind k) {
    kind = k;
    scalar.clear();
    keys.clear();
    vals.clear();
  }
  JsonNode *member(const std::string &k) {
    if (kind != OBJECT) reset(OBJECT);
    for (size_t i = 0; i < keys.size(); i++)
      if (keys[i] == k) return vals[i].get();
    keys.push_back(k);
    vals.emplace_back(new JsonNode);
    return vals.back().get();
  }
  JsonNode *element(size_t i) {
    if (kind != ARRAY) reset(ARRAY);
    while (vals.size() <= i) vals.emplace_back(new JsonNode);
    return vals[i].get();
  }
  static std::string quote(const char *s) {
    std::string o = "\"";
    for (; *s; s++) {
      if (*s == '"' || *s == '\\') o += '\\';
      o += *s;
    }
    return o + "\"";
  }
  std::string str() const {
    switch (kind) {
      case SCALAR:
        return scalar;
      case OBJECT: {
        std::string o = "{";
        for (size_t i = 0; i < keys.size(); i++)
          o += (i ? "," : "") + quote(keys[i].c_str()) + ":" + vals[i]->str();
        return o + "}";
      }
      case ARRAY: {
        std::string o = "[";
        for (size_t i = 0; i < vals.size(); i++)
          o += (i ? "," : "") + vals[i]->str();
        return o + "]";
      }
      default:
        return "null";
    }
  }
};

struct JsonRef {
  JsonNode *n;
  JsonRef operator[](const char *k) { return JsonRef{n->member(k)}; }
  JsonRef operator[](int i) { return JsonRef{n->element(i)}; }
  void set(const std::string &s) {
    n->reset(JsonNode::SCALAR);
    n->scalar = s;
  }
  JsonRef &operator=(bool v) { set(v ? "true" : "false"); return *this; }
  JsonRef &operator=(const char *v) { set(JsonNode::quote(v)); return *this; }
  JsonRef &operator=(char *v) { set(JsonNode::quote(v)); return *this; }
  JsonRef &operator=(const String &v) { set(JsonNode::quote(v.c_str())); return *this; }
  template <class T> JsonRef &operator=(T v) { set(String((double)v, 4).s); return *this; }
};

struct JsonDocument {
  JsonNode root;
  JsonRef operator[](const char *k) { return JsonRef{root.member(k)}; }
};

inline size_t measureJson(const JsonDocument &d) { return d.root.str().size(); }
inline size_t serializeJson(const JsonDocument &d, char *buf, size_t n) {
  const std::string o = d.root.str();
  snprintf(buf, n, "%s", o.c_str());
  return o.size() < n ? o.size() : n - 1;
}
