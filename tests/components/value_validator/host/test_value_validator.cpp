// Host regression tests for value_validator. Run with: python run_tests.py
#include <cstdio>
#include <string>
#include <vector>

#include "esphome/core/component.h"
#include "esphome/core/preferences.h"
#include "value_validator.h"

using esphome::value_validator::ValueValidator;

static int failures = 0;

#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
      failures++; \
    } \
  } while (0)

static constexpr uint32_t INTERVAL_MS = 60000;

// Feeds one frame of digits. Returns the published value, or -1 when the frame is rejected.
static int feed(ValueValidator &v, const std::string &digits, std::vector<float> confidences = {}) {
  std::vector<float> values;
  for (char c : digits)
    values.push_back(static_cast<float>(c - '0'));
  if (confidences.empty())
    confidences.assign(digits.size(), 0.99f);
  int out = -1;
  const bool ok = v.validate_reading(std::span<const float>(values), std::span<const float>(confidences), out);
  esphome::g_millis += INTERVAL_MS;
  return ok ? out : -1;
}

static void start(ValueValidator &v, const std::string &digits) {
  esphome::g_has_stored = false;
  v.setup();
  CHECK(feed(v, digits) == std::stoi(digits));
}

static void test_roll_over_publishes_only_what_was_read() {
  ValueValidator v;
  start(v, "00127");
  for (const char *frame : {"00128", "00128", "00129", "00129", "00130", "00131", "00132", "00133"})
    CHECK(feed(v, frame) == std::stoi(frame));
}

static void test_weak_changed_digit_rejects_the_frame() {
  ValueValidator v;
  start(v, "00199");
  CHECK(feed(v, "00200", {0.99f, 0.99f, 0.99f, 0.6f, 0.99f}) == -1);
  CHECK(v.get_last_valid_reading() == 199);
  CHECK(feed(v, "00200") == 200);
}

static void test_repeated_misread_is_not_accepted_quickly() {
  ValueValidator v;
  start(v, "00123");
  for (int i = 0; i < 3; i++)
    CHECK(feed(v, "80123") == -1);
  CHECK(feed(v, "00123") == 123);
}

static void test_low_confidence_never_confirms() {
  ValueValidator v;
  start(v, "00123");
  for (int i = 0; i < 30; i++)
    CHECK(feed(v, "00923", {0.99f, 0.99f, 0.86f, 0.99f, 0.99f}) == -1);
}

static void test_out_of_limit_value_is_confirmed_both_ways() {
  ValueValidator v;
  start(v, "00123");
  for (int i = 0; i < 9; i++)
    CHECK(feed(v, "00923") == -1);
  CHECK(feed(v, "00923") == 923);  // 10th agreeing frame, 9 minutes after the first
  for (int i = 0; i < 9; i++)
    CHECK(feed(v, "00124") == -1);
  CHECK(feed(v, "00124") == 124);
}

static void test_confirmation_needs_time_and_agreement() {
  ValueValidator v;
  v.set_confirmation_time(3600000);
  start(v, "00123");
  for (int i = 0; i < 30; i++)
    CHECK(feed(v, "00923") == -1);  // Enough frames, not enough time

  ValueValidator w;
  start(w, "00100");
  for (int i = 0; i < 40; i++)
    CHECK(feed(w, i % 2 == 0 ? "05000" : "07000") == -1);
}

static void test_flow_limit_scales_with_time() {
  ValueValidator v;
  v.set_max_flow_rate(5.0f);  // Per minute, plus a margin of 1
  start(v, "12345");
  CHECK(feed(v, "12444") == -1);  // +99 in one minute
  CHECK(feed(v, "12346") == 12346);
  esphome::g_millis += 9 * INTERVAL_MS;
  CHECK(feed(v, "12390") == 12390);  // +44 in ten minutes
}

static void test_small_decrease_and_hallucination() {
  ValueValidator v;
  start(v, "00123");
  CHECK(feed(v, "00120") == 120);
  CHECK(feed(v, "00100") == -1);
  for (int i = 0; i < 30; i++)
    CHECK(feed(v, "88888") == -1);

  ValueValidator w;
  start(w, "11110");
  CHECK(feed(w, "11111") == 11111);  // Identical digits next to the last value are real
}

static void test_decrease_respects_absolute_limit() {
  ValueValidator v;
  v.set_max_absolute_diff(1);  // Tighter than the default negative tolerance of 5
  start(v, "00123");
  CHECK(feed(v, "00120") == -1);
  CHECK(feed(v, "00122") == 122);

  ValueValidator w;
  w.set_max_flow_rate(0.1f);  // The flow limit is for consumption, not for small corrections
  start(w, "00123");
  CHECK(feed(w, "00120") == 120);
}

static void test_first_reading_and_restore() {
  esphome::g_has_stored = false;
  ValueValidator v;
  v.set_persist_state(true);
  v.setup();
  const std::vector<float> weak(5, 0.8f);
  CHECK(feed(v, "00050", weak) == -1);
  CHECK(feed(v, "00050", weak) == -1);
  CHECK(feed(v, "00050", weak) == 50);

  ValueValidator restored;
  restored.set_persist_state(true);
  restored.setup();
  CHECK(restored.get_last_valid_reading() == 50);
  CHECK(feed(restored, "00051") == 51);

  restored.set_last_valid_reading("00900");
  CHECK(feed(restored, "00901") == 901);
}

static void test_single_value_overload() {
  esphome::g_has_stored = false;
  ValueValidator v;
  v.setup();
  int out = -1;
  CHECK(v.validate_reading(500, 0.95f, out) && out == 500);
  CHECK(!v.validate_reading(9000, 0.95f, out) && out == 500);
  CHECK(!v.validate_reading(-1, 0.95f, out));
}

int main() {
  test_roll_over_publishes_only_what_was_read();
  test_weak_changed_digit_rejects_the_frame();
  test_repeated_misread_is_not_accepted_quickly();
  test_low_confidence_never_confirms();
  test_out_of_limit_value_is_confirmed_both_ways();
  test_confirmation_needs_time_and_agreement();
  test_flow_limit_scales_with_time();
  test_small_decrease_and_hallucination();
  test_decrease_respects_absolute_limit();
  test_first_reading_and_restore();
  test_single_value_overload();
  printf("%s (%d failures)\n", failures == 0 ? "PASSED" : "FAILED", failures);
  return failures == 0 ? 0 : 1;
}
