// =============================================================================
// ESP32-S3 self-balancing robot
//
//   MPU6050 (complementary-filter fusion) -> cascaded PID -> two NEMA17
//   steppers driven by TMC2209 in STEP/DIR mode.
//
// Control structure (see docs/TUNING.md):
//   speed loop : target velocity - wheel-speed estimate -> tilt setpoint
//   angle loop : tilt setpoint  - fused tilt angle       -> wheel step-rate
//   yaw mixing : differential step-rate for steering
//
// Serial console (115200 baud) lets you tune gains live; type 'h' for help.
// =============================================================================
#include <Arduino.h>

#include "config.h"
#include "filter.h"
#include "imu.h"
#include "motor.h"
#include "pid.h"

namespace {

Imu           g_imu;
StepperDriver g_motors;

Pid g_angle_pid(ANGLE_PID.kp, ANGLE_PID.ki, ANGLE_PID.kd,
                ANGLE_I_LIMIT, MAX_STEP_RATE);
Pid g_speed_pid(SPEED_PID.kp, SPEED_PID.ki, SPEED_PID.kd,
                SPEED_I_LIMIT, MAX_TILT_SETPOINT_DEG);
Pid g_yaw_pid(YAW_PID.kp, YAW_PID.ki, YAW_PID.kd, 100.0f, MAX_STEP_RATE);

enum class State { kFallen, kBalancing };
State g_state = State::kFallen;

float g_balance_offset = BALANCE_ANGLE_OFFSET;
float g_target_velocity = 0.0f;   // steps/s, forward reference
float g_target_yaw = 0.0f;        // steps/s, differential reference
float g_wheel_speed_est = 0.0f;   // low-pass of commanded base rate
float g_base_output = 0.0f;       // last base step-rate command

uint32_t g_last_control_us = 0;
uint32_t g_last_telemetry_ms = 0;
uint32_t g_last_ok_imu_ms = 0;

void enterFallen() {
  g_state = State::kFallen;
  g_motors.stop();
  g_motors.enable(false);
  g_angle_pid.reset();
  g_speed_pid.reset();
  g_yaw_pid.reset();
  g_base_output = 0.0f;
  g_wheel_speed_est = 0.0f;
}

void enterBalancing() {
  g_state = State::kBalancing;
  g_angle_pid.reset();
  g_speed_pid.reset();
  g_yaw_pid.reset();
  g_motors.enable(true);
}

void printHelp() {
  Serial.println(F("--- commands (send char, then a number where noted) ---"));
  Serial.println(F("  h            this help"));
  Serial.println(F("  e            toggle enable (force balance/stop)"));
  Serial.println(F("  c            recalibrate gyro (keep still)"));
  Serial.println(F("  p/i/d <val>  set ANGLE loop Kp/Ki/Kd"));
  Serial.println(F("  P/I/D <val>  set SPEED loop Kp/Ki/Kd"));
  Serial.println(F("  o <val>      set balance angle offset (deg)"));
  Serial.println(F("  v <val>      set target velocity (steps/s)"));
  Serial.println(F("  y <val>      set target yaw (steps/s)"));
  Serial.println(F("  ?            print current gains"));
}

void printGains() {
  Serial.printf("ANGLE Kp=%.3f Ki=%.3f Kd=%.3f | SPEED Kp=%.4f Ki=%.4f Kd=%.4f"
                " | offset=%.2f\n",
                ANGLE_PID.kp, ANGLE_PID.ki, ANGLE_PID.kd,
                SPEED_PID.kp, SPEED_PID.ki, SPEED_PID.kd, g_balance_offset);
}

// Live-tunable copies of the gains (config values are the defaults).
float a_kp = ANGLE_PID.kp, a_ki = ANGLE_PID.ki, a_kd = ANGLE_PID.kd;
float s_kp = SPEED_PID.kp, s_ki = SPEED_PID.ki, s_kd = SPEED_PID.kd;

void handleSerial() {
  if (!Serial.available()) return;
  const char cmd = Serial.read();
  switch (cmd) {
    case 'h': printHelp(); break;
    case '?': printGains(); break;
    case 'e':
      if (g_state == State::kBalancing) enterFallen();
      else enterBalancing();
      Serial.printf("state -> %s\n",
                    g_state == State::kBalancing ? "BALANCING" : "FALLEN");
      break;
    case 'c':
      Serial.println(F("calibrating gyro, keep still..."));
      g_imu.calibrateGyro();
      Serial.println(F("done"));
      break;
    case 'p': a_kp = Serial.parseFloat(); g_angle_pid.setGains(a_kp, a_ki, a_kd); break;
    case 'i': a_ki = Serial.parseFloat(); g_angle_pid.setGains(a_kp, a_ki, a_kd); break;
    case 'd': a_kd = Serial.parseFloat(); g_angle_pid.setGains(a_kp, a_ki, a_kd); break;
    case 'P': s_kp = Serial.parseFloat(); g_speed_pid.setGains(s_kp, s_ki, s_kd); break;
    case 'I': s_ki = Serial.parseFloat(); g_speed_pid.setGains(s_kp, s_ki, s_kd); break;
    case 'D': s_kd = Serial.parseFloat(); g_speed_pid.setGains(s_kp, s_ki, s_kd); break;
    case 'o': g_balance_offset = Serial.parseFloat(); break;
    case 'v': g_target_velocity = Serial.parseFloat(); break;
    case 'y': g_target_yaw = Serial.parseFloat(); break;
    default: break;  // ignore whitespace / unknown
  }
}

void controlStep(float dt) {
  // ---- Outer speed loop: velocity error -> desired tilt setpoint ----
  const float tilt_from_speed =
      g_speed_pid.update(g_target_velocity, g_wheel_speed_est, dt);
  const float tilt_setpoint =
      g_balance_offset +
      clampf(tilt_from_speed, -MAX_TILT_SETPOINT_DEG, MAX_TILT_SETPOINT_DEG);

  // ---- Inner angle loop: tilt error -> base wheel step-rate ----
  const float angle = g_imu.angle();
  g_base_output = MOTION_SIGN * g_angle_pid.update(tilt_setpoint, angle, dt);

  // Wheel-speed estimate (proxy from the commanded base rate, low-passed).
  constexpr float kSpeedLp = 0.02f;
  g_wheel_speed_est += kSpeedLp * (g_base_output - g_wheel_speed_est);

  // ---- Yaw mixing for steering ----
  const float yaw = g_target_yaw;  // simple open-loop yaw reference
  float left = g_base_output - yaw;
  float right = g_base_output + yaw;
  g_motors.setSpeeds(left, right);
}

void telemetry() {
  const uint32_t now = millis();
  if (now - g_last_telemetry_ms < TELEMETRY_MS) return;
  g_last_telemetry_ms = now;
  Serial.printf("st=%s ang=%.2f rate=%.1f set=%.2f base=%.0f vest=%.0f%s\n",
                g_state == State::kBalancing ? "B" : "F",
                g_imu.angle(), g_imu.rate(),
                g_balance_offset, g_base_output, g_wheel_speed_est,
                g_imu.healthy() ? "" : " IMU_FAULT");
}

}  // namespace

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);
  Serial.println(F("\nESP32-S3 self-balancing robot booting..."));

  if (!g_imu.begin()) {
    Serial.println(F("ERROR: MPU6050 not found. Check wiring/address."));
  } else {
    Serial.println(F("MPU6050 OK. Calibrating gyro, keep the robot still..."));
    g_imu.calibrateGyro();
    Serial.println(F("gyro calibrated."));
  }

  g_motors.begin();
#if TMC2209_UART
  if (!g_motors.configureUart()) {
    Serial.println(F("WARN: TMC2209 UART config failed; check UART wiring."));
  }
#endif

  g_angle_pid.setGains(a_kp, a_ki, a_kd);
  g_speed_pid.setGains(s_kp, s_ki, s_kd);
  printHelp();

  enterFallen();
  g_last_control_us = micros();
  g_last_ok_imu_ms = millis();
}

void loop() {
  handleSerial();

  // Fixed-rate control loop.
  const uint32_t now_us = micros();
  if (now_us - g_last_control_us < static_cast<uint32_t>(CONTROL_DT * 1e6f)) {
    return;
  }
  const float dt = (now_us - g_last_control_us) * 1e-6f;
  g_last_control_us = now_us;

  const bool imu_ok = g_imu.update(dt);
  const uint32_t now_ms = millis();
  if (imu_ok) g_last_ok_imu_ms = now_ms;

  // Safety: IMU timeout -> stop.
  if (now_ms - g_last_ok_imu_ms > IMU_TIMEOUT_MS) {
    if (g_state != State::kFallen) {
      Serial.println(F("IMU timeout -> stopping"));
      enterFallen();
    }
  }

  const float tilt = g_imu.angle();

  switch (g_state) {
    case State::kFallen:
      // Auto-recover once the robot is held upright again.
      if (imu_ok && fabsf(tilt - g_balance_offset) < RECOVER_ANGLE_DEG) {
        Serial.println(F("upright -> balancing"));
        enterBalancing();
      }
      break;
    case State::kBalancing:
      if (fabsf(tilt - g_balance_offset) > FALL_ANGLE_DEG) {
        Serial.println(F("fall detected -> stopping"));
        enterFallen();
      } else {
        controlStep(dt);
      }
      break;
  }

  telemetry();
}
