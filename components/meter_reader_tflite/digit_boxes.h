#pragma once

// Turns the camera window around a counter into one crop zone per wheel, with the meternet digit-box model
// (tools/digitbox.py). It needs no ESPHome header, so it is unit tested on the host.

// Also compiled by the PC test and by tools/autoconfig_server, which have no defines.h and set the macro themselves.
#if __has_include("esphome/core/defines.h")
#include "esphome/core/defines.h"
#endif
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "esphome/components/meter_window_finder/counter_finder.h"

namespace esphome::meter_reader_tflite_autoconfig {

using namespace meter_window_finder;  // counter_finder.h
using meter_window_reader::cut_window;

static constexpr int DIGIT_INPUT_SIZE = 416;
static constexpr int DIGIT_MAP_SIZE = 104;
static constexpr int DIGIT_BOX_CHANNELS = 6;
/// As many as the crop zones hold.
static constexpr int MAX_DIGITS = 16;

/// Where the turned window lies in the model's square input.
struct DigitInput {
  int left;
  int top;
  int width;  // size of the window in the input
  int height;
  int canvas_width;  // size of the turned window, which the zones count in
  int canvas_height;
};

/// @brief Fills the model's input: the window turned level, with grey round it, as the model was trained.
/// @param input  DIGIT_INPUT_SIZE x DIGIT_INPUT_SIZE x 3 values.
/// @param row    Scratch space for DIGIT_INPUT_SIZE * 3 values.
inline bool prepare_digit_input(const Frame &window, float rotation, uint8_t *input, float *row, DigitInput &place) {
  // The long side of the picture that is scaled to the input, in long sides of the window.
  static constexpr float ROOM = 1.6f;
  static constexpr uint8_t GREY = 127;

  const Rotation canvas(rotation, window.width, window.height);
  if (canvas.width() < 1 || canvas.height() < 1)
    return false;
  const float scale = DIGIT_INPUT_SIZE / (ROOM * static_cast<float>(std::max(canvas.width(), canvas.height())));
  place.canvas_width = canvas.width();
  place.canvas_height = canvas.height();
  place.width = std::max(static_cast<int>(std::lround(canvas.width() * scale)), 1);
  place.height = std::max(static_cast<int>(std::lround(canvas.height() * scale)), 1);
  place.left = (DIGIT_INPUT_SIZE - place.width) / 2;
  place.top = (DIGIT_INPUT_SIZE - place.height) / 2;
  if (!cut_window(window, rotation, {0, 0, canvas.width(), canvas.height()}, input, place.width, place.height, row))
    return false;

  // The picture lies at the start of the input; move its rows to their place, the last one first.
  static constexpr size_t ROW = static_cast<size_t>(DIGIT_INPUT_SIZE) * 3;
  const size_t picture_row = static_cast<size_t>(place.width) * 3;
  const size_t margin = static_cast<size_t>(place.left) * 3;
  for (int y = place.height - 1; y >= 0; y--) {
    uint8_t *out = input + static_cast<size_t>(place.top + y) * ROW;
    std::memmove(out + margin, input + static_cast<size_t>(y) * picture_row, picture_row);
    std::memset(out, GREY, margin);
    std::memset(out + margin + picture_row, GREY, ROW - margin - picture_row);
  }
  std::memset(input, GREY, static_cast<size_t>(place.top) * ROW);
  std::memset(input + static_cast<size_t>(place.top + place.height) * ROW, GREY,
              static_cast<size_t>(DIGIT_INPUT_SIZE - place.top - place.height) * ROW);
  return true;
}

/// @brief Finds the row of wheels in the outputs of the digit-box model.
class DigitLocator {
 public:
  /// @param heat  DIGIT_MAP_SIZE x DIGIT_MAP_SIZE logits: a wheel's centre.
  /// @param box   DIGIT_MAP_SIZE x DIGIT_MAP_SIZE x DIGIT_BOX_CHANNELS: offset of the centre (2), cosine and sine of
  ///              the double tilt, and logarithms of the width and the height, in cells.
  /// @param zones  Gets one zone per wheel of the turned window, from left to right; MAX_DIGITS long.
  /// @return The number of wheels.
  int locate(const Map &heat, const Map &box, const DigitInput &place, Zone *zones) {
    this->find_boxes_(heat, box);
    const int count = this->best_row_();
    if (count == 0)
      return 0;

    const float scale_x = static_cast<float>(place.canvas_width) / static_cast<float>(place.width);
    const float scale_y = static_cast<float>(place.canvas_height) / static_cast<float>(place.height);
    const auto clamped = [](float value, int limit) {
      return std::clamp(static_cast<int>(std::lround(value)), 0, limit);
    };
    int found = 0;
    // A zone is the model's box as it is: no resizing and no spacing of its own.
    for (int i = 0; i < count; i++) {
      const float x = this->row_[i].x - static_cast<float>(place.left);
      const float y = this->row_[i].y - static_cast<float>(place.top);
      const float width = this->row_[i].width / 2.0f;
      const float height = this->row_[i].height / 2.0f;
      const Zone zone{
          clamped((x - width) * scale_x, place.canvas_width), clamped((y - height) * scale_y, place.canvas_height),
          clamped((x + width) * scale_x, place.canvas_width), clamped((y + height) * scale_y, place.canvas_height)};
      if (zone.x1 < zone.x2 && zone.y1 < zone.y2)
        zones[found++] = zone;
    }
    return found;
  }

 protected:
  /// A wheel, in the pixels of the input.
  struct Box {
    float x;
    float y;
    float width;
    float height;
    float score;  // the logit
  };

  static constexpr int STRIDE = DIGIT_INPUT_SIZE / DIGIT_MAP_SIZE;
  static constexpr int MAX_BOXES = 64;
  // Logit of the score 0.3.
  static constexpr float MIN_LOGIT = -0.8472979f;

  static float median_(float *values, int count) {
    std::sort(values, values + count);
    return (values[(count - 1) / 2] + values[count / 2]) / 2.0f;
  }

  static bool is_peak_(const Map &heat, int x, int y) {
    const uint8_t value = heat.data[y * DIGIT_MAP_SIZE + x];
    for (int j = std::max(y - 1, 0); j <= std::min(y + 1, DIGIT_MAP_SIZE - 1); j++) {
      for (int i = std::max(x - 1, 0); i <= std::min(x + 1, DIGIT_MAP_SIZE - 1); i++) {
        if (heat.data[j * DIGIT_MAP_SIZE + i] > value)
          return false;
      }
    }
    return true;
  }

  /// Every wheel of the picture into boxes_, best first.
  void find_boxes_(const Map &heat, const Map &box) {
    // The best cells that are the highest of their neighbours.
    int cells = 0;
    for (int y = 0; y < DIGIT_MAP_SIZE; y++) {
      for (int x = 0; x < DIGIT_MAP_SIZE; x++) {
        const int cell = y * DIGIT_MAP_SIZE + x;
        if (heat.value(cell) <= MIN_LOGIT || !is_peak_(heat, x, y))
          continue;
        int at = cells;
        while (at > 0 && heat.data[this->cells_[at - 1]] < heat.data[cell])
          at--;
        if (at == MAX_BOXES)
          continue;
        cells = std::min(cells + 1, MAX_BOXES);
        std::copy_backward(this->cells_ + at, this->cells_ + cells - 1, this->cells_ + cells);
        this->cells_[at] = cell;
      }
    }

    this->count_ = 0;
    for (int i = 0; i < cells; i++) {
      const int cell = this->cells_[i];
      const size_t at = static_cast<size_t>(cell) * DIGIT_BOX_CHANNELS;
      const Box found{(static_cast<float>(cell % DIGIT_MAP_SIZE) + box.value(at) + 0.5f) * STRIDE,
                      (static_cast<float>(cell / DIGIT_MAP_SIZE) + box.value(at + 1) + 0.5f) * STRIDE,
                      std::exp(std::min(box.value(at + 4), 6.0f)) * STRIDE,
                      std::exp(std::min(box.value(at + 5), 6.0f)) * STRIDE, heat.value(cell)};
      // One wheel can have two peaks.
      bool other = true;
      for (int j = 0; j < this->count_ && other; j++) {
        const Box &kept = this->boxes_[j];
        other = std::hypot(found.x - kept.x, found.y - kept.y) >
                0.6f * std::min({found.width, found.height, kept.width, kept.height});
      }
      if (other)
        this->boxes_[this->count_++] = found;
    }
  }

  /// The wheels of the row with the largest sum of scores into row_, from left to right. The picture is level.
  int best_row_() {
    int best = 0;
    float best_score = 0.0f;
    for (int a = 0; a < this->count_; a++) {
      const Box &seed = this->boxes_[a];
      const float size = std::max(seed.width, seed.height);
      int members = 0;
      for (int i = 0; i < this->count_; i++) {
        const Box &other = this->boxes_[i];
        const float other_size = std::max(other.width, other.height);
        if (std::fabs(other.y - seed.y) < 0.4f * size && other_size > 0.65f * size && other_size < 1.55f * size)
          this->line_[members++] = other;
      }
      if (members == 0)
        continue;
      std::sort(this->line_, this->line_ + members, [](const Box &one, const Box &two) { return one.x < two.x; });
      float widths[MAX_BOXES];
      for (int i = 0; i < members; i++)
        widths[i] = this->line_[i].width;
      const float gap = 3.0f * median_(widths, members);

      // A wide gap ends a row: what lies past it is something else on the same line.
      int first = 0;
      float score = 0.0f;
      for (int i = 0; i < members; i++) {
        score += 1.0f / (1.0f + std::exp(-this->line_[i].score));
        if (i + 1 < members && this->line_[i + 1].x - this->line_[i].x <= gap)
          continue;
        if (score > best_score) {
          best_score = score;
          best = std::min(i + 1 - first, MAX_DIGITS);
          std::copy(this->line_ + first, this->line_ + first + best, this->row_);
        }
        first = i + 1;
        score = 0.0f;
      }
    }
    return best;
  }

  int cells_[MAX_BOXES];
  Box boxes_[MAX_BOXES];
  Box line_[MAX_BOXES];
  Box row_[MAX_DIGITS];
  int count_{0};
};

}  // namespace esphome::meter_reader_tflite_autoconfig

#endif  // USE_METER_READER_TFLITE_AUTOCONFIG
