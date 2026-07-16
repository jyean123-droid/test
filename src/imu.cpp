#include "imu.h"

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "config.h"

// ---- MPU6050 register map (subset) ----
namespace {
constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
constexpr uint8_t REG_CONFIG       = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
constexpr uint8_t REG_WHO_AM_I     = 0x75;

// Sensitivity for the configured full-scale ranges.
constexpr float ACCEL_LSB_PER_G   = 16384.0f;  // +/- 2g
constexpr float GYRO_LSB_PER_DPS  = 131.0f;    // +/- 250 dps
}  // namespace

Imu::Imu()
    : filter_(COMPLEMENTARY_TAU),
      angle_deg_(0.0f),
      accel_angle_deg_(0.0f),
      gyro_rate_dps_(0.0f),
      gyro_bias_x_(0.0f),
      healthy_(false) {}

bool Imu::writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool Imu::begin() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);

  // Probe WHO_AM_I.
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_WHO_AM_I);
  if (Wire.endTransmission(false) != 0) {
    healthy_ = false;
    return false;
  }
  if (Wire.requestFrom(static_cast<int>(MPU6050_ADDR), 1) != 1) {
    healthy_ = false;
    return false;
  }
  const uint8_t who = Wire.read();
  // MPU6050 returns 0x68; some clones (MPU6500/9250) differ but still work.
  (void)who;

  bool ok = true;
  ok &= writeReg(REG_PWR_MGMT_1, 0x01);    // wake, clock = gyro X PLL
  delay(10);
  ok &= writeReg(REG_SMPLRT_DIV, 0x00);    // sample rate = gyro rate / 1
  ok &= writeReg(REG_CONFIG, 0x03);        // DLPF ~44 Hz
  ok &= writeReg(REG_GYRO_CONFIG, 0x00);   // +/- 250 dps
  ok &= writeReg(REG_ACCEL_CONFIG, 0x00);  // +/- 2 g

  healthy_ = ok;
  return ok;
}

bool Imu::readRaw(int16_t* ax, int16_t* ay, int16_t* az,
                  int16_t* gx, int16_t* gy, int16_t* gz) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(static_cast<int>(MPU6050_ADDR), 14) != 14) return false;

  auto rd16 = []() -> int16_t {
    const uint8_t hi = Wire.read();
    const uint8_t lo = Wire.read();
    return static_cast<int16_t>((hi << 8) | lo);
  };
  *ax = rd16();
  *ay = rd16();
  *az = rd16();
  (void)rd16();  // temperature, skipped
  *gx = rd16();
  *gy = rd16();
  *gz = rd16();
  return true;
}

void Imu::calibrateGyro(int samples) {
  double sum = 0.0;
  int taken = 0;
  for (int i = 0; i < samples; ++i) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readRaw(&ax, &ay, &az, &gx, &gy, &gz)) {
      // Bias of the gyro axis used for the pitch rate (see update()).
      sum += gy;
      ++taken;
    }
    delay(2);
  }
  if (taken > 0) {
    gyro_bias_x_ = static_cast<float>(sum / taken);
  }
}

bool Imu::update(float dt) {
  int16_t ax, ay, az, gx, gy, gz;
  if (!readRaw(&ax, &ay, &az, &gx, &gy, &gz)) {
    healthy_ = false;
    return false;
  }
  healthy_ = true;

  // Convert to physical units.
  const float axg = ax / ACCEL_LSB_PER_G;
  const float ayg = ay / ACCEL_LSB_PER_G;
  const float azg = az / ACCEL_LSB_PER_G;

  // Pitch about the Y axis from the accelerometer (gravity direction).
  // NOTE(user): if your IMU is mounted differently, swap the axes here and/or
  // flip MPU_ANGLE_SIGN so that leaning forward yields a positive angle.
  const float accel_pitch =
      atan2f(-axg, sqrtf(ayg * ayg + azg * azg)) * 180.0f / PI;
  accel_angle_deg_ = MPU_ANGLE_SIGN * accel_pitch;

  // Gyro pitch rate (deg/s), bias-corrected.
  gyro_rate_dps_ = MPU_ANGLE_SIGN * (gy - gyro_bias_x_) / GYRO_LSB_PER_DPS;

  angle_deg_ = filter_.update(accel_angle_deg_, gyro_rate_dps_, dt);
  return true;
}
