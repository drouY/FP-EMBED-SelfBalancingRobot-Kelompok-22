// Uji IMU offset (native):  pio test -e native -f test_imu_offset
// Menguji logika kalibrasi offset MPU-6050 di src/main.cpp: bias giroskop (`gyro`),
// kriteria noise, titik seimbang `sp` (`zero`), dan complementary filter.
#include <unity.h>
#include <math.h>
#include <vector>
#include <stdlib.h>

// ---------- salinan dari main.cpp ----------
static const float DT = 0.005f, FILTER_TAU = 0.5f;

// average(): rata-rata sampel + simpangan baku (stdG). Versi 1 sumbu.
static bool average(const std::vector<float> &s, float &mean, float &stdG) {
  int n = (int)s.size(); float sum = 0, sq = 0;
  for (float v : s) { sum += v; sq += v * v; }
  mean = sum / n;
  stdG = sqrtf(fmaxf(0, sq / n - mean * mean));
  return true;
}
static bool gyroCalibrationAccepted(float stdG) { return stdG <= 1.0f; }       // handle("gyro")
static float gyroRate(float raw, float bias) { return raw - bias; }              // rate = (g - bias) . left
static bool zeroAccepted(float p, float stdG) { return fabsf(p) <= 15 && stdG <= 6; }  // handle("zero")

static float filterStep(float angle, float rate, float accAng, float accNorm, float dt) {
  float alpha = FILTER_TAU / (FILTER_TAU + dt);
  angle += rate * dt;
  if (accNorm > 0.8f && accNorm < 1.2f) angle = alpha * angle + (1 - alpha) * accAng;
  return angle;
}

void setUp() {}
void tearDown() {}

// ---------- bias giroskop ----------
void test_gyro_bias_is_mean_of_samples() {
  std::vector<float> s(600, 1.5f);                      // 600 sampel, offset tetap 1,5 deg/s
  float mean, sd; average(s, mean, sd);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.5f, mean);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.f, sd);
}
void test_gyro_bias_removed_gives_zero_rate_at_rest() {
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.f, gyroRate(1.5f, 1.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.f, gyroRate(11.5f, 1.5f));   // gerak 10 deg/s tetap terbaca
}
void test_gyro_calibration_rejected_when_moving() {
  std::vector<float> s; for (int i = 0; i < 600; i++) s.push_back(i % 2 ? 5.f : -5.f);   // robot digoyang
  float mean, sd; average(s, mean, sd);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.f, sd);
  TEST_ASSERT_FALSE(gyroCalibrationAccepted(sd));
}
void test_gyro_calibration_accepted_when_still() {
  std::vector<float> s; for (int i = 0; i < 600; i++) s.push_back(0.3f + (i % 2 ? 0.2f : -0.2f));
  float mean, sd; average(s, mean, sd);
  TEST_ASSERT_TRUE(gyroCalibrationAccepted(sd));
}
void test_uncorrected_bias_causes_drift_corrected_does_not() {
  float noBias = 0, withBias = 0;                       // gyro-only, 10 detik, robot diam
  for (int i = 0; i < 2000; i++) { noBias += 1.5f * DT; withBias += gyroRate(1.5f, 1.5f) * DT; }
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.f, noBias);        // drift 15 deg tanpa kalibrasi
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.f, withBias);
}

// ---------- titik seimbang (zero / sp) ----------
void test_zero_accepts_small_angle_and_steady_hand() { TEST_ASSERT_TRUE(zeroAccepted(13.3f, 2.f)); }
void test_zero_rejects_far_from_upright()            { TEST_ASSERT_FALSE(zeroAccepted(16.f, 1.f)); TEST_ASSERT_FALSE(zeroAccepted(-16.f, 1.f)); }
void test_zero_rejects_shaky_hand()                  { TEST_ASSERT_FALSE(zeroAccepted(5.f, 7.f)); }
void test_setpoint_offset_zeroes_error() {
  float sp = 13.3f, angle = 13.3f;
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.f, angle - sp);
}

// ---------- complementary filter (efek offset akselerometer vs gyro) ----------
void test_filter_alpha_about_099() { TEST_ASSERT_FLOAT_WITHIN(0.0005f, 0.9901f, FILTER_TAU / (FILTER_TAU + DT)); }
void test_filter_converges_to_accel_when_still() {
  float a = 0; for (int i = 0; i < 1500; i++) a = filterStep(a, 0.f, 10.f, 1.0f, DT);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 10.f, a);
}
void test_filter_corrects_uncorrected_gyro_drift() {
  float a = 0;                                          // bias sisa 0,5 deg/s, akselerometer menunjuk 0
  for (int i = 0; i < 4000; i++) a = filterStep(a, 0.5f, 0.f, 1.0f, DT);
  TEST_ASSERT_TRUE(fabsf(a) < 0.5f);                    // tidak lari terus, tertahan di bawah ~0,25 deg
}
void test_filter_ignores_accel_when_jerked() {
  float a = 0; for (int i = 0; i < 200; i++) a = filterStep(a, 0.f, 50.f, 1.5f, DT);
  TEST_ASSERT_EQUAL_FLOAT(0.f, a);
}

// ---------- skala sensor ----------
void test_mpu_scale_factors() {
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.f, 16384 / 16384.f);          // +-2 g
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 100.f, 6550 / 65.5f);           // +-500 deg/s
  TEST_ASSERT_EQUAL_INT(-256, (int16_t)((0xFF << 8) | 0x00));
}

int main(int, char **) {
  UNITY_BEGIN();
  RUN_TEST(test_gyro_bias_is_mean_of_samples);
  RUN_TEST(test_gyro_bias_removed_gives_zero_rate_at_rest);
  RUN_TEST(test_gyro_calibration_rejected_when_moving);
  RUN_TEST(test_gyro_calibration_accepted_when_still);
  RUN_TEST(test_uncorrected_bias_causes_drift_corrected_does_not);
  RUN_TEST(test_zero_accepts_small_angle_and_steady_hand);
  RUN_TEST(test_zero_rejects_far_from_upright);
  RUN_TEST(test_zero_rejects_shaky_hand);
  RUN_TEST(test_setpoint_offset_zeroes_error);
  RUN_TEST(test_filter_alpha_about_099);
  RUN_TEST(test_filter_converges_to_accel_when_still);
  RUN_TEST(test_filter_corrects_uncorrected_gyro_drift);
  RUN_TEST(test_filter_ignores_accel_when_jerked);
  RUN_TEST(test_mpu_scale_factors);
  return UNITY_END();
}
