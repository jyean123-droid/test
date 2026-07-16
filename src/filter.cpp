#include "filter.h"

ComplementaryFilter::ComplementaryFilter(float tau)
    : tau_(tau), angle_deg_(0.0f), seeded_(false) {}

void ComplementaryFilter::seed(float angle_deg) {
  angle_deg_ = angle_deg;
  seeded_ = true;
}

float ComplementaryFilter::update(float accel_angle_deg, float gyro_rate_dps,
                                  float dt) {
  if (!seeded_) {
    seed(accel_angle_deg);
    return angle_deg_;
  }
  const float gyro_integrated = angle_deg_ + gyro_rate_dps * dt;
  angle_deg_ = tau_ * gyro_integrated + (1.0f - tau_) * accel_angle_deg;
  return angle_deg_;
}
