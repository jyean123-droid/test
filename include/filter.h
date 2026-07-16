#pragma once

// Complementary filter for tilt-angle estimation from a 6-axis IMU.
// Pure/hardware-independent so it can be unit tested on a host.
//
// The complementary filter fuses:
//   - the accelerometer-derived angle (absolute but noisy / sensitive to
//     linear acceleration), and
//   - the integrated gyro rate (smooth but drifts over time),
// producing a stable, low-latency angle estimate.
class ComplementaryFilter {
 public:
  // tau: filter coefficient in [0,1). Effective time constant ~ tau*dt/(1-tau).
  explicit ComplementaryFilter(float tau);

  // Seed the estimate with a known angle (e.g. the initial accel angle).
  void seed(float angle_deg);

  // accel_angle_deg: absolute tilt from the accelerometer.
  // gyro_rate_dps:   angular rate about the same axis (deg/s).
  // dt:              timestep (s).
  // Returns the fused angle (deg).
  float update(float accel_angle_deg, float gyro_rate_dps, float dt);

  float angle() const { return angle_deg_; }

 private:
  float tau_;
  float angle_deg_;
  bool  seeded_;
};
