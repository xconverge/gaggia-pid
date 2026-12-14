#pragma once

#include <math.h>
#include <stdint.h>

// Relay (Astrom-Hagglund) autotune.
//
// Switches the heater between `low` and `high` duty around the setpoint (with
// hysteresis) and measures the resulting oscillation. The ultimate gain uses
// the duty swing that was actually applied (after clamping to 0..100), so the
// result can't be inflated by an out-of-range step.
//
// Gains are computed with Tyreus-Luyben rules, which are much less aggressive
// than Ziegler-Nichols and suit slow, lag-dominated thermal plants.
class RelayAutotune {
 public:
  enum State { IDLE, RUNNING, DONE, FAILED };

  static const int CYCLES_TO_MEASURE = 3;
  static const uint32_t TIMEOUT_MS = 60UL * 60UL * 1000UL;

  void start(float setpoint, float baseOutput, float step, float hysteresis,
             uint32_t nowMs) {
    setpoint_ = setpoint;
    base_ = baseOutput;
    high_ = fminf(100.0f, baseOutput + step);
    low_ = fmaxf(0.0f, baseOutput - step);
    hyst_ = hysteresis;
    startMs_ = nowMs;
    relayHigh_ = true;
    first_ = true;
    switches_ = 0;
    haveMin_ = haveMax_ = false;
    ampSum_ = 0;
    periodSum_ = 0;
    nAmp_ = nPeriod_ = 0;
    state_ = RUNNING;
  }

  void cancel() {
    if (state_ == RUNNING) state_ = IDLE;
  }

  // Feed a new measurement; returns the duty (0..100) to apply.
  float update(float input, uint32_t nowMs) {
    if (state_ != RUNNING) return low_;

    if (nowMs - startMs_ > TIMEOUT_MS) {
      state_ = FAILED;
      return low_;
    }

    if (first_) {
      relayHigh_ = input < setpoint_;
      phaseMin_ = phaseMax_ = input;
      phaseMaxMs_ = nowMs;
      first_ = false;
    }

    if (relayHigh_) {
      if (input < phaseMin_) phaseMin_ = input;
      if (input > setpoint_ + hyst_) {
        relayHigh_ = false;
        switches_++;
        if (switches_ > 2) {
          lastMin_ = phaseMin_;
          haveMin_ = true;
        }
        phaseMax_ = input;
        phaseMaxMs_ = nowMs;
      }
    } else {
      if (input > phaseMax_) {
        phaseMax_ = input;
        phaseMaxMs_ = nowMs;
      }
      if (input < setpoint_ - hyst_) {
        relayHigh_ = true;
        switches_++;
        if (switches_ > 2) {
          if (haveMax_) {
            periodSum_ += (float)(phaseMaxMs_ - lastMaxMs_) / 1000.0f;
            nPeriod_++;
          }
          lastMaxMs_ = phaseMaxMs_;
          haveMax_ = true;
          if (haveMin_) {
            ampSum_ += (phaseMax_ - lastMin_) / 2.0f;
            nAmp_++;
          }
        }
        phaseMin_ = input;
      }
    }

    if (nPeriod_ >= CYCLES_TO_MEASURE && nAmp_ >= CYCLES_TO_MEASURE) {
      finish();
    }

    return relayHigh_ ? high_ : low_;
  }

  State state() const { return state_; }
  bool running() const { return state_ == RUNNING; }
  float ku() const { return ku_; }
  float pu() const { return pu_; }
  float kp() const { return kp_; }
  float ki() const { return ki_; }
  float kd() const { return kd_; }
  int cyclesMeasured() const { return nPeriod_; }
  // Steady-state duty the relay was centred on; the PID resumes from here
  float baseOutput() const { return base_; }

 private:
  void finish() {
    const float a = ampSum_ / nAmp_;
    pu_ = periodSum_ / nPeriod_;
    const float d = (high_ - low_) / 2.0f;
    if (a <= hyst_ || pu_ <= 0 || d <= 0) {
      state_ = FAILED;
      return;
    }
    ku_ = 4.0f * d / (3.14159265f * sqrtf(a * a - hyst_ * hyst_));

    // Tyreus-Luyben PID
    kp_ = ku_ / 2.2f;
    ki_ = kp_ / (2.2f * pu_);
    kd_ = kp_ * pu_ / 6.3f;
    state_ = DONE;
  }

  State state_ = IDLE;
  float setpoint_ = 0, base_ = 0, high_ = 0, low_ = 0, hyst_ = 0;
  uint32_t startMs_ = 0;
  bool relayHigh_ = true, first_ = true;
  int switches_ = 0;
  float phaseMin_ = 0, phaseMax_ = 0;
  uint32_t phaseMaxMs_ = 0, lastMaxMs_ = 0;
  bool haveMin_ = false, haveMax_ = false;
  float lastMin_ = 0;
  float ampSum_ = 0, periodSum_ = 0;
  int nAmp_ = 0, nPeriod_ = 0;
  float ku_ = 0, pu_ = 0, kp_ = 0, ki_ = 0, kd_ = 0;
};
