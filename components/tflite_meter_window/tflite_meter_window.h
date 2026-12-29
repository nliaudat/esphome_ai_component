#pragma once

#include "esphome/core/defines.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

#ifdef USE_TFLITE_MICRO_HELPER
#include "esphome/components/tflite_output_processor/output_processor.h"
#endif

namespace esphome::tflite_meter_window {

/// Classes of one slot: the digits 0-9, then "no wheel".
static constexpr size_t CLASSES = 11;
static constexpr size_t BLANK = CLASSES - 1;
static constexpr size_t MAX_SLOTS = 16;

/// @brief The digits read from a counter.
struct WindowReading {
  char digits[MAX_SLOTS + 1]{};  // NUL-terminated, leading zeros included
  size_t count{0};
  /// The lowest probability among the digits read and of "no wheel" in the slot after the last one.
  float confidence{0.0f};
};

/// @brief Reads the digits of a slots x CLASSES probability matrix, left to right.
///
/// Reading stops at the first slot whose "no wheel" probability reaches @p blank_threshold. A slot before that takes
/// its likeliest digit, even where "no wheel" is likelier: a faint or part-way last wheel would be dropped otherwise.
///
/// @param score `score(index)` returns the value at slot * CLASSES + class.
/// @return false when there are too many slots or a score is NaN; @p reading is then empty.
template<typename Score> bool read_window(WindowReading &reading, size_t slots, float blank_threshold, Score &&score) {
  reading = {};
  if (slots == 0 || slots > MAX_SLOTS)
    return false;
  WindowReading result;
  result.confidence = 1.0f;
  for (size_t slot = 0; slot < slots; slot++) {
    const float blank = score(slot * CLASSES + BLANK);
    size_t best = 0;
    float best_score = score(slot * CLASSES);
    bool nan = std::isnan(blank) || std::isnan(best_score);
    for (size_t digit = 1; digit < BLANK; digit++) {
      const float value = score(slot * CLASSES + digit);
      nan |= std::isnan(value);
      if (value > best_score) {
        best = digit;
        best_score = value;
      }
    }
    if (nan)
      return false;
    if (blank >= blank_threshold) {
      result.confidence = std::min(result.confidence, blank);
      break;
    }
    result.confidence = std::min(result.confidence, best_score);
    result.digits[result.count++] = static_cast<char>('0' + best);
  }
  reading = result;
  return true;
}

#ifdef USE_TFLITE_MICRO_HELPER
/// @brief Decodes a [1, slots, CLASSES] output into the digits of a counter.
class MeterWindowDecoder final : public tflite_output_processor::OutputDecoder {
 public:
  MeterWindowDecoder(float blank_threshold, float confidence_threshold)
      : blank_threshold_(blank_threshold), confidence_threshold_(confidence_threshold) {}

  bool decode(TfLiteTensor *const *outputs, size_t count) override;

  /// The latest reading; empty after an output that could not be decoded.
  const WindowReading &reading() const { return this->reading_; }
  /// False for a reading to check: no digit at all, or a confidence below the threshold.
  bool is_sure() const { return this->reading_.count != 0 && this->reading_.confidence >= this->confidence_threshold_; }

 protected:
  float blank_threshold_;
  float confidence_threshold_;
  WindowReading reading_{};
};
#endif

}  // namespace esphome::tflite_meter_window
