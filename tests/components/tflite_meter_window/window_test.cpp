// Host test of the reading rule in tflite_meter_window.h, run by test_meter_window.py.

#include "tflite_meter_window.h"
#include "vectors.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using esphome::tflite_meter_window::BLANK;
using esphome::tflite_meter_window::CLASSES;
using esphome::tflite_meter_window::MAX_SLOTS;
using esphome::tflite_meter_window::read_window;
using esphome::tflite_meter_window::WindowReading;

static int failures = 0;

static void check(bool ok, const char *what) {
  if (!ok) {
    fprintf(stderr, "FAILED: %s\n", what);
    failures++;
  }
}

/// Slots that each give one class a probability, and the rest to another class.
struct Matrix {
  std::vector<float> scores;
  Matrix &slot(size_t best, float score, size_t other = 0) {
    std::vector<float> row(CLASSES, 0.0f);
    row[other] = 1.0f - score;
    row[best] = score;
    this->scores.insert(this->scores.end(), row.begin(), row.end());
    return *this;
  }
  bool read(WindowReading &reading) const {
    return read_window(reading, this->scores.size() / CLASSES, 0.9f, [this](size_t i) { return this->scores[i]; });
  }
};

int main() {
  // What meternet's tools/reading.py and tools/read.py give for the vectors.
  struct Expected {
    const char *name;
    const char *digits;
    float confidence;
  };
  static constexpr Expected EXPECTED[] = {
      {"own_recent_0", "00284070", 0.586f}, {"own_recent_1", "00284237", 0.996f}, {"own_recent_2", "00225735", 0.855f},
      {"own_recent_3", "00226877", 0.961f}, {"test_dryad5_0", "00000", 0.996f},   {"test_dryad5_1", "14879", 0.996f},
      {"test_dryad6_0", "006602", 0.414f},  {"test_dryad6_1", "009527", 0.406f},
  };
  static_assert(std::size(EXPECTED) == meter_window::VECTOR_COUNT);
  WindowReading reading;
  for (size_t i = 0; i < meter_window::VECTOR_COUNT; i++) {
    const auto &vector = meter_window::VECTORS[i];
    const Expected &expected = EXPECTED[i];
    check(strcmp(vector.name, expected.name) == 0, "the vectors are the expected ones");
    const bool ok = read_window(reading, sizeof(vector.output) / CLASSES, 0.9f,
                                [&vector](size_t index) { return vector.output[index] / 256.0f; });
    check(ok && strcmp(reading.digits, expected.digits) == 0 && reading.count == strlen(expected.digits), vector.name);
    check(std::fabs(reading.confidence - expected.confidence) < 0.001f, "confidence of a vector");
  }

  // "No wheel" as the likeliest class, but not sure enough: the likeliest digit is read.
  check(Matrix().slot(4, 1.0f).slot(BLANK, 0.85f, 7).slot(BLANK, 1.0f).read(reading), "an unsure blank");
  check(strcmp(reading.digits, "47") == 0 && std::fabs(reading.confidence - 0.15f) < 0.001f, "an unsure blank is read");

  // Slots after the first sure blank do not count.
  check(Matrix().slot(4, 0.8f).slot(BLANK, 0.95f).slot(5, 0.2f).read(reading), "a slot after a blank");
  check(strcmp(reading.digits, "4") == 0 && std::fabs(reading.confidence - 0.8f) < 0.001f, "it is left out");

  // The blank after the last digit counts in the confidence.
  check(Matrix().slot(4, 1.0f).slot(BLANK, 0.92f).read(reading) && std::fabs(reading.confidence - 0.92f) < 0.001f,
        "confidence of the blank");

  check(Matrix().slot(BLANK, 1.0f).read(reading) && reading.count == 0 && reading.digits[0] == '\0', "no wheel at all");

  Matrix full;
  for (size_t i = 0; i < MAX_SLOTS; i++)
    full.slot(9, 1.0f);
  check(full.read(reading) && reading.count == MAX_SLOTS && strlen(reading.digits) == MAX_SLOTS, "every slot is used");
  check(!full.slot(9, 1.0f).read(reading) && reading.count == 0, "too many slots");
  check(!Matrix().read(reading), "no slot");

  Matrix nan;
  nan.slot(1, 1.0f).slot(2, 1.0f).scores[CLASSES + 5] = NAN;
  check(!nan.read(reading) && reading.count == 0, "a NaN score");

  return failures == 0 ? 0 : 1;
}
