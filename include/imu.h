#pragma once

#include <stdint.h>
#include "filter.h"

// Minimal MPU6050 driver + tilt estimation, built directly on the Arduino Wire
// library (no external IMU dependency). Provides gyro-bias calibration and a
// complementary-filter fused pitch angle.
class Imu {
 public:
  Imu();

  // Initialize I2C and the MPU6050. Returns false if the device is not found.
  bool begin();

  // Measure and store the gyro zero-rate bias. Keep the robot perfectly still.
  // samples: number of averaged readings.
  void calibrateGyro(int samples = 1000);

  // Read the sensor and update the fused angle. Returns false on I2C failure.
  // Call once per control tick with the loop dt (seconds).
  bool update(float dt);

  float angle() const { return angle_deg_; }        // fused pitch (deg)
  float rate() const { return gyro_rate_dps_; }      // pitch rate (deg/s)
  float accelAngle() const { return accel_angle_deg_; }
  bool  healthy() const { return healthy_; }

 private:
  bool writeReg(uint8_t reg, uint8_t value);
  bool readRaw(int16_t* ax, int16_t* ay, int16_t* az,
               int16_t* gx, int16_t* gy, int16_t* gz);

  ComplementaryFilter filter_;
  float angle_deg_;
  float accel_angle_deg_;
  float gyro_rate_dps_;
  float gyro_bias_x_;   // stored in raw LSB
  bool  healthy_;
};
