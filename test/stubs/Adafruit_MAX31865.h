#pragma once
#include "Arduino.h"
enum { MAX31865_3WIRE = 1 };
#define MAX31865_FAULT_HIGHTHRESH 0x80
#define MAX31865_FAULT_LOWTHRESH 0x40
#define MAX31865_FAULT_REFINLOW 0x20
#define MAX31865_FAULT_REFINHIGH 0x10
#define MAX31865_FAULT_RTDINLOW 0x08
#define MAX31865_FAULT_OVUV 0x04
uint16_t simReadRtd();
extern uint8_t g_fault;
struct Adafruit_MAX31865 {
  Adafruit_MAX31865(int8_t, int8_t, int8_t, int8_t) {}
  bool begin(int) { return true; }
  uint16_t readRTD() { simAdvance(75); return simReadRtd(); }
  uint8_t readFault() { return g_fault; }
  void clearFault() {}
};
