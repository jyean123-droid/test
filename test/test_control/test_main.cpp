// Host (native) unit tests for the hardware-independent control math.
// Run with:  pio test -e native
#include <unity.h>
#include <math.h>

#include "filter.h"
#include "pid.h"

void setUp() {}
void tearDown() {}

// ---- clampf ----
void test_clampf() {
  TEST_ASSERT_EQUAL_FLOAT(5.0f, clampf(5.0f, 0.0f, 10.0f));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, clampf(-3.0f, 0.0f, 10.0f));
  TEST_ASSERT_EQUAL_FLOAT(10.0f, clampf(42.0f, 0.0f, 10.0f));
}

// ---- PID basics ----
void test_pid_proportional() {
  Pid pid(2.0f, 0.0f, 0.0f, 100.0f, 100.0f);
  // error = 10, output = Kp*error = 20
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 20.0f, pid.update(10.0f, 0.0f, 0.01f));
}

void test_pid_output_clamped() {
  Pid pid(100.0f, 0.0f, 0.0f, 100.0f, 5.0f);
  TEST_ASSERT_EQUAL_FLOAT(5.0f, pid.update(10.0f, 0.0f, 0.01f));
  TEST_ASSERT_EQUAL_FLOAT(-5.0f, pid.update(-10.0f, 0.0f, 0.01f));
}

void test_pid_integral_windup_limited() {
  Pid pid(0.0f, 1.0f, 0.0f, 3.0f, 100.0f);
  for (int i = 0; i < 1000; ++i) pid.update(1.0f, 0.0f, 0.1f);
  // integral clamped to i_limit (3.0), output = Ki*integral = 3.0
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 3.0f, pid.integral());
}

void test_pid_zero_dt_safe() {
  Pid pid(1.0f, 1.0f, 1.0f, 100.0f, 100.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(1.0f, 0.0f, 0.0f));
}

void test_pid_reset() {
  Pid pid(0.0f, 1.0f, 0.0f, 100.0f, 100.0f);
  pid.update(1.0f, 0.0f, 1.0f);
  TEST_ASSERT_TRUE(fabsf(pid.integral()) > 0.0f);
  pid.reset();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.integral());
}

// Derivative on measurement: a setpoint step must NOT produce a derivative kick.
void test_pid_no_derivative_kick_on_setpoint_change() {
  Pid pid(0.0f, 0.0f, 5.0f, 100.0f, 1000.0f);
  pid.update(0.0f, 0.0f, 0.1f);          // prime
  const float out = pid.update(50.0f, 0.0f, 0.1f);  // big setpoint jump
  TEST_ASSERT_EQUAL_FLOAT(0.0f, out);    // measurement unchanged -> no D term
}

// ---- Complementary filter ----
void test_filter_seeds_on_first_update() {
  ComplementaryFilter f(0.98f);
  const float a = f.update(12.5f, 0.0f, 0.01f);
  TEST_ASSERT_EQUAL_FLOAT(12.5f, a);
}

void test_filter_tracks_gyro_short_term() {
  ComplementaryFilter f(0.98f);
  f.seed(0.0f);
  // accel says 0, gyro says +100 dps for 0.01s => integrate ~ +1 deg,
  // heavily weighted by tau.
  const float a = f.update(0.0f, 100.0f, 0.01f);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.98f * 1.0f, a);
}

void test_filter_converges_to_accel() {
  ComplementaryFilter f(0.90f);
  f.seed(0.0f);
  // With zero gyro, repeated updates pull the estimate toward the accel angle.
  float a = 0.0f;
  for (int i = 0; i < 500; ++i) a = f.update(10.0f, 0.0f, 0.01f);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 10.0f, a);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_clampf);
  RUN_TEST(test_pid_proportional);
  RUN_TEST(test_pid_output_clamped);
  RUN_TEST(test_pid_integral_windup_limited);
  RUN_TEST(test_pid_zero_dt_safe);
  RUN_TEST(test_pid_reset);
  RUN_TEST(test_pid_no_derivative_kick_on_setpoint_change);
  RUN_TEST(test_filter_seeds_on_first_update);
  RUN_TEST(test_filter_tracks_gyro_short_term);
  RUN_TEST(test_filter_converges_to_accel);
  return UNITY_END();
}
