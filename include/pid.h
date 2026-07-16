#pragma once

// Pure, hardware-independent PID controller so it can be unit tested on a host.
// Features: derivative-on-measurement (avoids derivative kick on setpoint
// changes), integral clamping (anti-windup), and output clamping.
class Pid {
 public:
  Pid(float kp, float ki, float kd, float i_limit, float out_limit);

  void setGains(float kp, float ki, float kd);
  void setIntegralLimit(float i_limit) { i_limit_ = i_limit; }
  void setOutputLimit(float out_limit) { out_limit_ = out_limit; }

  // Reset internal state (call when re-enabling the controller).
  void reset();

  // Run one step. dt in seconds (> 0). Returns the clamped control output.
  float update(float setpoint, float measurement, float dt);

  float integral() const { return integral_; }

 private:
  float kp_, ki_, kd_;
  float i_limit_;
  float out_limit_;
  float integral_;
  float prev_measurement_;
  bool  has_prev_;
};

// Clamp helper shared across modules.
inline float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
