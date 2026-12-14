#pragma once
#include "Arduino.h"
struct EEPROMStub {
  uint8_t data[512];
  EEPROMStub() { memset(data, 0xFF, sizeof data); }
  void begin(size_t) {}
  template <class T> void get(int a, T &v) { memcpy(&v, data + a, sizeof(T)); }
  template <class T> void put(int a, const T &v) { memcpy(data + a, &v, sizeof(T)); }
  bool commit() { return true; }
};
extern EEPROMStub EEPROM;
