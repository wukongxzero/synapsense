// Native regression tests for the S4 detector (run: pio test -e native).
#include <unity.h>
#include "../../src/detector.h"

using det::Detector; using det::Event; using det::State;

static constexpr float SHAKE_RMS = 0.50f, SHAKE_HZ = 4.0f;   // clearly a seizure-like window
static constexpr float CALM_RMS  = 0.02f, CALM_HZ  = 0.4f;   // rest
static constexpr float SHAKE_GYRO = 150.0f;                  // dps: the wrist rotates while shaking

static int feed(Detector& d, int n, bool valid, float rms, float hz, float gyro = SHAKE_GYRO) {
  int alerts = 0;
  for (int i = 0; i < n; ++i) alerts += (d.update(valid, rms, hz, gyro) == Event::Alert);
  return alerts;
}

void setUp() {}
void tearDown() {}

void test_rest_never_alerts() {
  Detector d;
  TEST_ASSERT_EQUAL(0, feed(d, 200, true, CALM_RMS, CALM_HZ));
  TEST_ASSERT_EQUAL(State::Normal, d.state());
}

void test_alert_after_exactly_confirm_windows() {
  Detector d;
  TEST_ASSERT_EQUAL(0, feed(d, det::CONFIRM_WINDOWS - 1, true, SHAKE_RMS, SHAKE_HZ));
  TEST_ASSERT_EQUAL(1, feed(d, 1, true, SHAKE_RMS, SHAKE_HZ));
  TEST_ASSERT_EQUAL(State::Alert, d.state());
}

void test_long_seizure_gives_one_alert() {   // one event = one alert (cooldown)
  Detector d;
  TEST_ASSERT_EQUAL(1, feed(d, 12 * det::COOLDOWN_WINDOWS, true, SHAKE_RMS, SHAKE_HZ));
  TEST_ASSERT_EQUAL(State::Cooldown, d.state());
  TEST_ASSERT_EQUAL(det::COOLDOWN_WINDOWS, d.count());
}

void test_rearming_requires_a_valid_release() {
  Detector d;
  const float between = (det::RMS_ON_G + det::RMS_OFF_G) / 2;
  feed(d, det::CONFIRM_WINDOWS, true, SHAKE_RMS, SHAKE_HZ);
  feed(d, det::COOLDOWN_WINDOWS + 2, true, between, SHAKE_HZ);
  feed(d, 1, false, CALM_RMS, CALM_HZ);
  TEST_ASSERT_EQUAL(0, feed(d, det::CONFIRM_WINDOWS, true, SHAKE_RMS, SHAKE_HZ));

  feed(d, 1, true, det::RMS_OFF_G, SHAKE_HZ);
  TEST_ASSERT_EQUAL(State::Normal, d.state());
  TEST_ASSERT_EQUAL(1, feed(d, det::CONFIRM_WINDOWS, true, SHAKE_RMS, SHAKE_HZ));
}

void test_release_during_cooldown_allows_a_separate_event() {
  Detector d;
  feed(d, det::CONFIRM_WINDOWS, true, SHAKE_RMS, SHAKE_HZ);
  feed(d, 1, true, SHAKE_RMS, CALM_HZ);  // motion left the alert frequency band
  TEST_ASSERT_EQUAL(0, feed(d, det::COOLDOWN_WINDOWS - 1, true, SHAKE_RMS, SHAKE_HZ));
  TEST_ASSERT_EQUAL(State::Normal, d.state());
  TEST_ASSERT_EQUAL(1, feed(d, det::CONFIRM_WINDOWS, true, SHAKE_RMS, SHAKE_HZ));
}

void test_rearms_after_cooldown() {
  Detector d;
  feed(d, det::CONFIRM_WINDOWS, true, SHAKE_RMS, SHAKE_HZ);          // alert
  feed(d, 1 + det::COOLDOWN_WINDOWS, true, CALM_RMS, CALM_HZ);       // alert window + cooldown
  TEST_ASSERT_EQUAL(State::Normal, d.state());
  TEST_ASSERT_EQUAL(1, feed(d, det::CONFIRM_WINDOWS, true, SHAKE_RMS, SHAKE_HZ));
  TEST_ASSERT_EQUAL_UINT32(2, d.alerts());
}

void test_short_burst_does_not_alert() {      // e.g. one hard shake / brushing for a moment
  Detector d;
  TEST_ASSERT_EQUAL(0, feed(d, det::CONFIRM_WINDOWS - 1, true, SHAKE_RMS, SHAKE_HZ));
  TEST_ASSERT_EQUAL(0, feed(d, 1, true, CALM_RMS, CALM_HZ));
  TEST_ASSERT_EQUAL(State::Normal, d.state());
  TEST_ASSERT_EQUAL(0, feed(d, det::CONFIRM_WINDOWS - 1, true, SHAKE_RMS, SHAKE_HZ));
}

void test_wrong_frequency_is_not_candidate() {  // strong but slow (walking ~1-2 Hz) or too fast
  Detector d;
  TEST_ASSERT_EQUAL(0, feed(d, 20, true, SHAKE_RMS, 1.5f));
  TEST_ASSERT_EQUAL(0, feed(d, 20, true, SHAKE_RMS, 12.0f));
}

void test_weak_rhythm_is_not_candidate() {      // right frequency, too little energy (typing-like)
  Detector d;
  TEST_ASSERT_EQUAL(0, feed(d, 20, true, det::RMS_ON_G - 0.01f, SHAKE_HZ));
}

void test_hysteresis_keeps_suspect_between_thresholds() {
  Detector d;
  feed(d, 1, true, SHAKE_RMS, SHAKE_HZ);                       // enter at > RMS_ON
  const float between = 0.5f * (det::RMS_ON_G + det::RMS_OFF_G);
  TEST_ASSERT_EQUAL(1, feed(d, det::CONFIRM_WINDOWS - 1, true, between, SHAKE_HZ));
}

void test_second_event_also_waits_for_release() {  // each alert must reset the release flag
  Detector d;
  feed(d, det::CONFIRM_WINDOWS, true, SHAKE_RMS, SHAKE_HZ);          // event 1: alert
  feed(d, 1 + det::COOLDOWN_WINDOWS, true, CALM_RMS, CALM_HZ);       // released, back to normal
  TEST_ASSERT_EQUAL(State::Normal, d.state());
  // Event 2 never stops: exactly one more alert, however long it lasts.
  TEST_ASSERT_EQUAL(1, feed(d, det::CONFIRM_WINDOWS + 5 * det::COOLDOWN_WINDOWS, true, SHAKE_RMS, SHAKE_HZ));
  TEST_ASSERT_EQUAL(State::Cooldown, d.state());
}

void test_no_rotation_is_not_candidate() {      // strong rhythmic vibration but the wrist doesn't turn
  Detector d;
  TEST_ASSERT_EQUAL(0, feed(d, 20, true, SHAKE_RMS, SHAKE_HZ, det::GYRO_ON_DPS - 1.0f));
  TEST_ASSERT_EQUAL(State::Normal, d.state());
}

void test_gyro_threshold_is_inclusive() {
  Detector d;
  TEST_ASSERT_EQUAL(1, feed(d, det::CONFIRM_WINDOWS, true, SHAKE_RMS, SHAKE_HZ, det::GYRO_ON_DPS));
}

void test_invalid_windows_hold_state() {
  Detector d;
  feed(d, det::CONFIRM_WINDOWS - 1, true, SHAKE_RMS, SHAKE_HZ);
  TEST_ASSERT_EQUAL(0, feed(d, 5, false, CALM_RMS, CALM_HZ));  // gaps: no evidence, no reset
  TEST_ASSERT_EQUAL(State::Suspect, d.state());
  TEST_ASSERT_EQUAL(1, feed(d, 1, true, SHAKE_RMS, SHAKE_HZ));
}

void test_band_edges_inclusive() {
  Detector d1, d2;
  TEST_ASSERT_EQUAL(1, feed(d1, det::CONFIRM_WINDOWS, true, SHAKE_RMS, det::BAND_LO_HZ));
  TEST_ASSERT_EQUAL(1, feed(d2, det::CONFIRM_WINDOWS, true, SHAKE_RMS, det::BAND_HI_HZ));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_rest_never_alerts);
  RUN_TEST(test_alert_after_exactly_confirm_windows);
  RUN_TEST(test_long_seizure_gives_one_alert);
  RUN_TEST(test_rearming_requires_a_valid_release);
  RUN_TEST(test_release_during_cooldown_allows_a_separate_event);
  RUN_TEST(test_rearms_after_cooldown);
  RUN_TEST(test_short_burst_does_not_alert);
  RUN_TEST(test_wrong_frequency_is_not_candidate);
  RUN_TEST(test_weak_rhythm_is_not_candidate);
  RUN_TEST(test_hysteresis_keeps_suspect_between_thresholds);
  RUN_TEST(test_second_event_also_waits_for_release);
  RUN_TEST(test_no_rotation_is_not_candidate);
  RUN_TEST(test_gyro_threshold_is_inclusive);
  RUN_TEST(test_invalid_windows_hold_state);
  RUN_TEST(test_band_edges_inclusive);
  return UNITY_END();
}
