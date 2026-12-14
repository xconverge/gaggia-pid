#pragma once

// Small PID controller tailored for a boiler.
//
// - The caller supplies dt each step, so the gains always mean the same thing
//   regardless of loop timing (Ki in 1/s, Kd in s).
// - Proportional term is split by setpoint weight `beta`:
//     beta = 0 -> proportional-on-measurement (P_ON_M, no overshoot, slow)
//     beta = 1 -> proportional-on-error (P_ON_E, faster, may overshoot)
//   The P-on-measurement part accumulates into the integrator sum, exactly as
//   Brett Beauregard's PID_v1 does, so beta = 0 reproduces v1 behaviour.
// - Derivative is on measurement with a first-order low-pass filter.
// - Integrator sum is clamped to the output limits (anti-windup).
class PidController {
 public:
  void setTunings(float kp, float ki, float kd, float beta) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
    beta_ = beta;
  }

  void setOutputLimits(float lo, float hi) {
    lo_ = lo;
    hi_ = hi;
    sum_ = clamp(sum_);
  }

  void setDerivativeFilter(float tauSeconds) { dTau_ = tauSeconds; }

  // Bumpless (re)start: future output continues from `output` at `input`.
  void reset(float setpoint, float input, float output) {
    lastInput_ = input;
    dFiltered_ = 0;
    sum_ = clamp(output - kp_ * beta_ * (setpoint - input));
    pTerm_ = kp_ * beta_ * (setpoint - input);
    dTerm_ = 0;
    output_ = clamp(output);
  }

  float compute(float setpoint, float input, float dt) {
    if (dt <= 0) return output_;

    const float error = setpoint - input;
    const float dInput = input - lastInput_;
    lastInput_ = input;

    sum_ += ki_ * error * dt;
    sum_ -= kp_ * (1.0f - beta_) * dInput;
    sum_ = clamp(sum_);

    const float rate = dInput / dt;
    const float alpha = dt / (dTau_ + dt);
    dFiltered_ += alpha * (rate - dFiltered_);

    pTerm_ = kp_ * beta_ * error;
    dTerm_ = -kd_ * dFiltered_;
    output_ = clamp(pTerm_ + sum_ + dTerm_);
    return output_;
  }

  float kp() const { return kp_; }
  float ki() const { return ki_; }
  float kd() const { return kd_; }
  float beta() const { return beta_; }
  float output() const { return output_; }
  float pTerm() const { return pTerm_; }
  float iTerm() const { return sum_; }
  float dTerm() const { return dTerm_; }

 private:
  float clamp(float v) const { return v < lo_ ? lo_ : (v > hi_ ? hi_ : v); }

  float kp_ = 0, ki_ = 0, kd_ = 0, beta_ = 0;
  float lo_ = 0, hi_ = 100;
  float dTau_ = 2.0f;
  float sum_ = 0, lastInput_ = 0, dFiltered_ = 0;
  float pTerm_ = 0, dTerm_ = 0, output_ = 0;
};
