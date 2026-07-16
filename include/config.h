#pragma once

// =============================================================================
// config.h  -  Central configuration for the ESP32-S3 self-balancing robot.
//
// Everything that depends on YOUR hardware wiring, mechanics and tuning lives
// here. Values marked "TODO(user)" are placeholders you MUST verify/adjust for
// your build. See docs/WIRING.md and docs/TUNING.md.
// =============================================================================

// ------------------------------- I2C / IMU -----------------------------------
// MPU6050 is on the ESP32-S3 I2C bus.
static constexpr int   PIN_I2C_SDA        = 8;    // TODO(user): match your board
static constexpr int   PIN_I2C_SCL        = 9;    // TODO(user): match your board
static constexpr uint32_t I2C_CLOCK_HZ    = 400000;   // 400 kHz fast-mode
static constexpr uint8_t MPU6050_ADDR     = 0x68;     // 0x69 if AD0 is high

// ---------------------------- Stepper drivers --------------------------------
// Two NEMA17 motors driven by TMC2209 modules in legacy STEP/DIR mode.
// (UART/StealthChop configuration is optional; see TMC2209_UART below.)
//
// LEFT motor
static constexpr int PIN_L_STEP   = 4;    // TODO(user)
static constexpr int PIN_L_DIR    = 5;    // TODO(user)
static constexpr int PIN_L_EN     = 6;    // TODO(user), active LOW on TMC2209
// RIGHT motor
static constexpr int PIN_R_STEP   = 15;   // TODO(user)
static constexpr int PIN_R_DIR    = 16;   // TODO(user)
static constexpr int PIN_R_EN     = 17;   // TODO(user), active LOW on TMC2209

// If your two drivers are mirrored on the chassis, one direction must be
// inverted so "forward" means the same thing for both wheels.
static constexpr bool L_DIR_INVERT = false;   // TODO(user)
static constexpr bool R_DIR_INVERT = true;    // TODO(user)

// Microstepping set on the TMC2209 (MS1/MS2 pins or via UART). Full step of a
// standard NEMA17 is 1.8 deg => 200 full steps/rev.
static constexpr int  MOTOR_FULL_STEPS_PER_REV = 200;
static constexpr int  MICROSTEPS               = 16;     // TODO(user): match MS1/MS2
static constexpr float STEPS_PER_REV =
    static_cast<float>(MOTOR_FULL_STEPS_PER_REV) * MICROSTEPS;

// Optional: TMC2209 UART configuration. Set to 1 to configure current /
// StealthChop over a shared UART. If 0, the driver is used purely in STEP/DIR
// mode and MS1/MS2/current are set by hardware/jumpers.
#define TMC2209_UART 0
#if TMC2209_UART
static constexpr int   PIN_TMC_UART_RX = 18;   // TODO(user) ESP32 RX  <- driver TX
static constexpr int   PIN_TMC_UART_TX = 19;   // TODO(user) ESP32 TX  -> driver RX
static constexpr long  TMC_UART_BAUD   = 115200;
static constexpr float TMC_RMS_CURRENT = 800;  // mA, TODO(user): motor rating
static constexpr uint8_t TMC_ADDR_L    = 0b00; // MS1=LOW,  MS2=LOW
static constexpr uint8_t TMC_ADDR_R    = 0b01; // MS1=HIGH, MS2=LOW
#endif

// --------------------------- Control loop timing -----------------------------
static constexpr float CONTROL_HZ = 200.0f;                 // main loop rate
static constexpr float CONTROL_DT = 1.0f / CONTROL_HZ;      // seconds

// ----------------------------- Sensor fusion ---------------------------------
// Complementary filter coefficient. angle = TAU/(TAU+dt) blends gyro (fast) and
// accelerometer (slow, gravity reference). Larger TAU => trust gyro more.
static constexpr float COMPLEMENTARY_TAU = 0.98f;

// Physical mounting: which accelerometer axes define the tilt (pitch) plane and
// the sign so that leaning forward yields a positive angle.
// Set MPU_ANGLE_SIGN to +1 or -1 after checking with the serial monitor.
static constexpr float MPU_ANGLE_SIGN = 1.0f;   // TODO(user): verify

// The balance angle (degrees) at which the robot's center of mass is over the
// wheels. Rarely exactly 0 due to weight distribution. Tune with 'b' command.
static constexpr float BALANCE_ANGLE_OFFSET = 0.0f;   // TODO(user): tune

// ------------------------------- Safety --------------------------------------
// If |tilt| exceeds this, the robot has fallen: cut motors.
static constexpr float FALL_ANGLE_DEG = 45.0f;
// Re-enable only when the robot is brought back within this angle.
static constexpr float RECOVER_ANGLE_DEG = 8.0f;
// Hard cap on commanded wheel speed (steps/second) to protect mechanics.
static constexpr float MAX_STEP_RATE = 32000.0f;   // TODO(user): verify safe max
// If no successful IMU read for this long, treat as a fault and stop.
static constexpr uint32_t IMU_TIMEOUT_MS = 50;

// ------------------------- Cascaded PID gains --------------------------------
// Outer loop: wheel speed -> desired tilt angle setpoint.
// Inner loop: tilt angle  -> wheel acceleration (step-rate change).
//
// Start with the inner (angle) loop only; add the speed loop once balancing.
// All gains are placeholders — see docs/TUNING.md for the procedure.
struct PidGains {
  float kp;
  float ki;
  float kd;
};

// Inner angle loop (the one that actually keeps the robot upright).
static constexpr PidGains ANGLE_PID   = { 34.0f, 220.0f, 0.55f };  // TODO(user): tune
// Outer speed loop (drives the robot to zero net wheel speed / commanded speed).
static constexpr PidGains SPEED_PID   = { 0.045f, 0.05f, 0.0f };   // TODO(user): tune
// Optional yaw (steering) loop to hold/rotate heading.
static constexpr PidGains YAW_PID     = { 1.2f, 0.0f, 0.02f };     // TODO(user): tune

// Integral windup limits.
static constexpr float ANGLE_I_LIMIT = 400.0f;
static constexpr float SPEED_I_LIMIT = 12.0f;   // degrees of tilt setpoint
// Clamp on the tilt setpoint the speed loop may request.
static constexpr float MAX_TILT_SETPOINT_DEG = 12.0f;

// ------------------------------- Telemetry -----------------------------------
static constexpr long  SERIAL_BAUD          = 115200;
static constexpr uint32_t TELEMETRY_MS      = 50;   // print interval

// ------------------------- Drive direction sign ------------------------------
// Relates a positive tilt angle to the wheel direction that corrects it. If the
// robot drives the wrong way and accelerates its own fall, flip this sign (or
// flip MPU_ANGLE_SIGN / the DIR inverts). See docs/TUNING.md.
static constexpr float MOTION_SIGN = -1.0f;   // TODO(user): verify
