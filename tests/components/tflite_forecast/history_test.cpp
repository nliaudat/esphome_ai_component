// PC test of forecast_history.h, run by test_forecast_history.py. It checks the history rules and prints
// the inputs of the "constant history" case of forecast-test-vectors.json.

#include <cstdio>
#include <cstdlib>

#include "forecast_history.h"

using esphome::tflite_forecast::FEATURE_COUNT;
using esphome::tflite_forecast::ForecastHistory;
using esphome::tflite_forecast::Readings;
using Status = esphome::tflite_forecast::FeatureStatus;

static const Readings CONSTANT{20.5f, 21.0f, 2.0f, 100.0f};
static const Readings NOTHING{NAN, NAN, NAN, NAN};

#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      std::fprintf(stderr, "line %d: %s\n", __LINE__, #condition); \
      std::exit(1); \
    } \
  } while (false)

// One 15 minute step of one reading a minute.
static void step(ForecastHistory &history, const Readings &readings) {
  for (int i = 0; i < 15; i++)
    history.add(readings);
  history.close_step();
}

static Status status(const ForecastHistory &history) {
  float out[FEATURE_COUNT];
  return history.features(12.0f, 15, out);
}

int main() {
  ForecastHistory history;
  CHECK(history.hours_filled() == 0);
  CHECK(status(history) == Status::FEATURE_STATUS_MISSING_READING);

  for (int i = 0; i < ForecastHistory::STEPS - 1; i++)
    step(history, CONSTANT);
  CHECK(history.hours_filled() == 47);
  CHECK(status(history) == Status::FEATURE_STATUS_SHORT_HISTORY);
  step(history, CONSTANT);
  CHECK(history.hours_filled() == 48);
  CHECK(status(history) == Status::FEATURE_STATUS_OK);

  float out[FEATURE_COUNT];
  CHECK(history.features(12.0f, 15, out) == Status::FEATURE_STATUS_OK);
  for (size_t i = 0; i < FEATURE_COUNT; i++)
    std::printf("%.6f\n", out[i]);

  // A missing signal now, and back again.
  history.add({20.5f, 21.0f, INFINITY, 100.0f});
  CHECK(status(history) == Status::FEATURE_STATUS_MISSING_READING);
  history.add(CONSTANT);
  CHECK(status(history) == Status::FEATURE_STATUS_OK);

  // A lost step blocks the forecast only while it sits on a lag, here 1 h after it.
  step(history, CONSTANT);  // closes the readings added above
  step(history, NOTHING);
  history.add(CONSTANT);
  CHECK(status(history) == Status::FEATURE_STATUS_OK);
  for (int i = 0; i < 4; i++)
    step(history, CONSTANT);
  CHECK(status(history) == Status::FEATURE_STATUS_HISTORY_GAP);
  step(history, CONSTANT);
  CHECK(status(history) == Status::FEATURE_STATUS_OK);

  // A window needs 80 % of its steps: 10 of the 12 of the last 3 hours, not 9.
  for (int i = 0; i < ForecastHistory::STEPS; i++)
    step(history, CONSTANT);
  step(history, NOTHING);
  step(history, NOTHING);
  for (int i = 0; i < 5; i++)  // so that no missing step sits on a lag
    step(history, CONSTANT);
  CHECK(status(history) == Status::FEATURE_STATUS_OK);
  ForecastHistory gaps = history;
  step(gaps, NOTHING);
  step(gaps, CONSTANT);
  CHECK(status(gaps) == Status::FEATURE_STATUS_HISTORY_GAP);
  return 0;
}
