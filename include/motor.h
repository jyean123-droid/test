#pragma once

#include <stdint.h>

// Dual NEMA17 stepper control via TMC2209 drivers in STEP/DIR mode.
//
// Step pulses are produced by a hardware-timer ISR using a per-motor DDS
// (phase accumulator), so the main control loop only sets a signed target
// speed in steps/second and the timing is handled in the background.
class StepperDriver {
 public:
  // Initialize pins and start the step-generation timer. Motors start disabled.
  void begin();

  // Enable / disable the drivers (EN is active LOW on TMC2209).
  void enable(bool on);
  bool enabled() const { return enabled_; }

  // Set signed target speeds in steps/second (sign = direction).
  // Values are clamped to +/- MAX_STEP_RATE.
  void setSpeeds(float left_sps, float right_sps);

  // Immediately stop both motors (sets target speed to zero).
  void stop();

#if TMC2209_UART
  // Optional: configure run current and StealthChop over UART. Requires the
  // TMCStepper library (add to lib_deps). Safe no-op if UART build is disabled.
  bool configureUart();
#endif

 private:
  bool enabled_ = false;
};
