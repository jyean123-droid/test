#include "pid.h"

Pid::Pid(float kp, float ki, float kd, float i_limit, float out_limit)
    : kp_(kp), ki_(ki), kd_(kd), i_limit_(i_limit), out_limit_(out_limit),
      integral_(0.0f), prev_measurement_(0.0f), has_prev_(false) {}

void Pid::setGains(float kp, float ki, float kd) {
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
}

void Pid::reset() {
  integral_ = 0.0f;
  prev_measurement_ = 0.0f;
  has_prev_ = false;
}

float Pid::update(float setpoint, float measurement, float dt) {
  if (dt <= 0.0f) {
    return 0.0f;
  }
  const float error = setpoint - measurement;

  // Integral with anti-windup clamp.
  integral_ += error * dt;
  integral_ = clampf(integral_, -i_limit_, i_limit_);

  // Derivative on measurement (negative sign) to avoid setpoint-change kick.
  float derivative = 0.0f;
  if (has_prev_) {
    derivative = -(measurement - prev_measurement_) / dt;
  }
  prev_measurement_ = measurement;
  has_prev_ = true;

  float output = kp_ * error + ki_ * integral_ + kd_ * derivative;
  return clampf(output, -out_limit_, out_limit_);
}
