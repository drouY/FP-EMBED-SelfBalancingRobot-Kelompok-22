// Uji PWM motor (native):  pio test -e native -f test_pwm_motor
// Menguji logika PWM di src/main.cpp: shape() (deadband + batas maxPwm),
// arah pin & duty motor(), inversi motor (invL/invR), dan ramp kalibrasi deadband (dbl/dbr).
#include <unity.h>
#include <math.h>
#include <stdlib.h>
#include <algorithm>

// ---------- salinan dari main.cpp ----------
static int shape(float u, int db, int limit) {
  if (fabsf(u) < 0.5f) return 0;
  int p = std::min((int)(fabsf(u) + db), limit);
  return u > 0 ? p : -p;
}

struct MotorCmd { int pinA, pinB, duty; };           // pinA/pinB: 0 = LOW, 1 = HIGH
static MotorCmd motorCmd(int speed, int inv) {       // motor(): speed * inv
  speed *= inv;
  return { speed > 0, speed < 0, std::min(abs(speed), 255) };
}

static int rampPwm(unsigned long elapsedMs) { return (int)(elapsedMs / 50); }   // +20 per detik
static int deadbandFromRamp(int pwmWhenMoved) { return std::max(0, pwmWhenMoved - 4); }

void setUp() {}
void tearDown() {}

// ---------- shape(): deadband dan batas ----------
void test_shape_deadzone_returns_zero() { TEST_ASSERT_EQUAL_INT(0, shape(0.4f, 70, 220)); TEST_ASSERT_EQUAL_INT(0, shape(-0.4f, 70, 220)); }
void test_shape_adds_deadband()         { TEST_ASSERT_EQUAL_INT(80, shape(10.f, 70, 220)); }
void test_shape_keeps_sign()            { TEST_ASSERT_EQUAL_INT(-80, shape(-10.f, 70, 220)); }
void test_shape_clamps_to_maxpwm()      { TEST_ASSERT_EQUAL_INT(210, shape(500.f, 70, 210)); TEST_ASSERT_EQUAL_INT(-210, shape(-500.f, 70, 210)); }
void test_shape_uses_each_motor_deadband() {
  TEST_ASSERT_EQUAL_INT(80, shape(10.f, 70, 220));     // kiri
  TEST_ASSERT_EQUAL_INT(65, shape(10.f, 55, 220));     // kanan dengan deadband berbeda
}
void test_shape_default_maxpwm_never_exceeds_255() {
  for (float u = -1000; u <= 1000; u += 7.3f) TEST_ASSERT_TRUE(abs(shape(u, 150, 230)) <= 230);
}

// ---------- motor(): arah dan duty ----------
void test_motor_forward()  { MotorCmd c = motorCmd(120, 1);  TEST_ASSERT_EQUAL_INT(1, c.pinA); TEST_ASSERT_EQUAL_INT(0, c.pinB); TEST_ASSERT_EQUAL_INT(120, c.duty); }
void test_motor_reverse()  { MotorCmd c = motorCmd(-120, 1); TEST_ASSERT_EQUAL_INT(0, c.pinA); TEST_ASSERT_EQUAL_INT(1, c.pinB); TEST_ASSERT_EQUAL_INT(120, c.duty); }
void test_motor_stop()     { MotorCmd c = motorCmd(0, 1);    TEST_ASSERT_EQUAL_INT(0, c.pinA); TEST_ASSERT_EQUAL_INT(0, c.pinB); TEST_ASSERT_EQUAL_INT(0, c.duty); }
void test_motor_inverted() { MotorCmd c = motorCmd(120, -1); TEST_ASSERT_EQUAL_INT(0, c.pinA); TEST_ASSERT_EQUAL_INT(1, c.pinB); TEST_ASSERT_EQUAL_INT(120, c.duty); }
void test_motor_duty_capped_255() { TEST_ASSERT_EQUAL_INT(255, motorCmd(400, 1).duty); TEST_ASSERT_EQUAL_INT(255, motorCmd(-400, 1).duty); }

// ---------- ramp kalibrasi deadband (dbl / dbr) ----------
void test_ramp_rate_20_pwm_per_second() {
  TEST_ASSERT_EQUAL_INT(0,  rampPwm(0));
  TEST_ASSERT_EQUAL_INT(20, rampPwm(1000));
  TEST_ASSERT_EQUAL_INT(150, rampPwm(7500));
}
void test_deadband_subtracts_reaction_time() {
  TEST_ASSERT_EQUAL_INT(66, deadbandFromRamp(70));
  TEST_ASSERT_EQUAL_INT(0,  deadbandFromRamp(3));       // tidak boleh negatif
}

int main(int, char **) {
  UNITY_BEGIN();
  RUN_TEST(test_shape_deadzone_returns_zero);
  RUN_TEST(test_shape_adds_deadband);
  RUN_TEST(test_shape_keeps_sign);
  RUN_TEST(test_shape_clamps_to_maxpwm);
  RUN_TEST(test_shape_uses_each_motor_deadband);
  RUN_TEST(test_shape_default_maxpwm_never_exceeds_255);
  RUN_TEST(test_motor_forward);
  RUN_TEST(test_motor_reverse);
  RUN_TEST(test_motor_stop);
  RUN_TEST(test_motor_inverted);
  RUN_TEST(test_motor_duty_capped_255);
  RUN_TEST(test_ramp_rate_20_pwm_per_second);
  RUN_TEST(test_deadband_subtracts_reaction_time);
  return UNITY_END();
}
