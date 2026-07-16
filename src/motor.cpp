#include "motor.h"

#include <Arduino.h>
#include <math.h>

#include "config.h"
#include "pid.h"  // for clampf

// Step-generation ISR frequency. Each motor can emit up to ~STEP_ISR_HZ/2
// clean rising edges per second; keep MAX_STEP_RATE comfortably below this.
static constexpr uint32_t STEP_ISR_HZ = 40000;

namespace {
// Shared state between the ISR and the control loop. Accessed atomically enough
// for 32-bit aligned scalars on the ESP32; speed writes are single stores.
volatile int32_t g_acc_l = 0;
volatile int32_t g_acc_r = 0;
volatile int32_t g_rate_l = 0;   // |steps/s|
volatile int32_t g_rate_r = 0;
volatile bool    g_dir_l = false;
volatile bool    g_dir_r = false;
volatile bool    g_enabled = false;

hw_timer_t* g_timer = nullptr;
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

inline void writeDir(int pin, bool forward, bool invert) {
  digitalWrite(pin, (forward ^ invert) ? HIGH : LOW);
}

void IRAM_ATTR onStepTimer() {
  // Clear any pulse asserted on the previous tick (creates the falling edge).
  digitalWrite(PIN_L_STEP, LOW);
  digitalWrite(PIN_R_STEP, LOW);

  if (!g_enabled) return;

  g_acc_l += g_rate_l;
  if (g_acc_l >= static_cast<int32_t>(STEP_ISR_HZ)) {
    g_acc_l -= static_cast<int32_t>(STEP_ISR_HZ);
    digitalWrite(PIN_L_STEP, HIGH);
  }
  g_acc_r += g_rate_r;
  if (g_acc_r >= static_cast<int32_t>(STEP_ISR_HZ)) {
    g_acc_r -= static_cast<int32_t>(STEP_ISR_HZ);
    digitalWrite(PIN_R_STEP, HIGH);
  }
}
}  // namespace

void StepperDriver::begin() {
  pinMode(PIN_L_STEP, OUTPUT);
  pinMode(PIN_L_DIR, OUTPUT);
  pinMode(PIN_L_EN, OUTPUT);
  pinMode(PIN_R_STEP, OUTPUT);
  pinMode(PIN_R_DIR, OUTPUT);
  pinMode(PIN_R_EN, OUTPUT);

  digitalWrite(PIN_L_STEP, LOW);
  digitalWrite(PIN_R_STEP, LOW);
  enable(false);

#if defined(ESP_ARDUINO_VERSION) && \
    (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
  // Arduino-ESP32 3.x API.
  g_timer = timerBegin(1000000);  // 1 MHz tick
  timerAttachInterrupt(g_timer, &onStepTimer);
  timerAlarm(g_timer, 1000000UL / STEP_ISR_HZ, true, 0);
#else
  // Arduino-ESP32 2.x API.
  g_timer = timerBegin(0, 80, true);  // prescaler 80 => 1 MHz tick
  timerAttachInterrupt(g_timer, &onStepTimer, true);
  timerAlarmWrite(g_timer, 1000000UL / STEP_ISR_HZ, true);
  timerAlarmEnable(g_timer);
#endif
}

void StepperDriver::enable(bool on) {
  enabled_ = on;
  // EN is active LOW on the TMC2209.
  digitalWrite(PIN_L_EN, on ? LOW : HIGH);
  digitalWrite(PIN_R_EN, on ? LOW : HIGH);
  portENTER_CRITICAL(&g_mux);
  g_enabled = on;
  if (!on) {
    g_rate_l = 0;
    g_rate_r = 0;
  }
  portEXIT_CRITICAL(&g_mux);
}

void StepperDriver::setSpeeds(float left_sps, float right_sps) {
  left_sps = clampf(left_sps, -MAX_STEP_RATE, MAX_STEP_RATE);
  right_sps = clampf(right_sps, -MAX_STEP_RATE, MAX_STEP_RATE);

  const bool l_fwd = left_sps >= 0.0f;
  const bool r_fwd = right_sps >= 0.0f;
  writeDir(PIN_L_DIR, l_fwd, L_DIR_INVERT);
  writeDir(PIN_R_DIR, r_fwd, R_DIR_INVERT);

  const int32_t l_rate = static_cast<int32_t>(fabsf(left_sps));
  const int32_t r_rate = static_cast<int32_t>(fabsf(right_sps));

  portENTER_CRITICAL(&g_mux);
  g_dir_l = l_fwd;
  g_dir_r = r_fwd;
  g_rate_l = l_rate;
  g_rate_r = r_rate;
  portEXIT_CRITICAL(&g_mux);
}

void StepperDriver::stop() {
  portENTER_CRITICAL(&g_mux);
  g_rate_l = 0;
  g_rate_r = 0;
  portEXIT_CRITICAL(&g_mux);
}

#if TMC2209_UART
#include <TMCStepper.h>
bool StepperDriver::configureUart() {
  static HardwareSerial tmc_serial(1);
  tmc_serial.begin(TMC_UART_BAUD, SERIAL_8N1, PIN_TMC_UART_RX, PIN_TMC_UART_TX);
  static TMC2209Stepper driver_l(&tmc_serial, 0.11f, TMC_ADDR_L);
  static TMC2209Stepper driver_r(&tmc_serial, 0.11f, TMC_ADDR_R);
  driver_l.begin();
  driver_r.begin();
  driver_l.rms_current(TMC_RMS_CURRENT);
  driver_r.rms_current(TMC_RMS_CURRENT);
  driver_l.microsteps(MICROSTEPS);
  driver_r.microsteps(MICROSTEPS);
  driver_l.en_spreadCycle(false);  // StealthChop (quiet)
  driver_r.en_spreadCycle(false);
  driver_l.pdn_disable(true);      // use UART for control
  driver_r.pdn_disable(true);
  return driver_l.test_connection() == 0 && driver_r.test_connection() == 0;
}
#endif
