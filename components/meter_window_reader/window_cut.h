#pragma once

// Cuts the counter out of a camera frame as the model's training windows were cut. It needs no ESPHome header, so it
// is unit tested on the host.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace esphome::meter_window_reader {

/// An RGB888 frame, rows without padding.
struct Frame {
  const uint8_t *data;
  int width;
  int height;
};

/// A rectangle in the pixels of the rotated frame; x2 and y2 are the first column and row after it.
struct Zone {
  int x1;
  int y1;
  int x2;
  int y2;
};

/// @brief A clockwise rotation of a frame onto a canvas that holds the whole of it.
class Rotation {
 public:
  Rotation(float degrees, int width, int height) {
    float turn = std::fmod(degrees, 360.0f);
    if (turn < 0.0f)
      turn += 360.0f;
    // Exact for quarter turns, so those do not blend neighbouring pixels.
    const int quarters = static_cast<int>(turn / 90.0f);
    if (turn == static_cast<float>(quarters) * 90.0f) {
      static constexpr float QUARTER_COS[4] = {1.0f, 0.0f, -1.0f, 0.0f};
      static constexpr float QUARTER_SIN[4] = {0.0f, 1.0f, 0.0f, -1.0f};
      this->cos_ = QUARTER_COS[quarters & 3];
      this->sin_ = QUARTER_SIN[quarters & 3];
    } else {
      const float radians = turn * 3.14159265f / 180.0f;
      this->cos_ = std::cos(radians);
      this->sin_ = std::sin(radians);
    }
    const auto w = static_cast<float>(width);
    const auto h = static_cast<float>(height);
    this->width_ = static_cast<int>(w * std::fabs(this->cos_) + h * std::fabs(this->sin_));
    this->height_ = static_cast<int>(w * std::fabs(this->sin_) + h * std::fabs(this->cos_));
    // Where the centre of the canvas pixel 0,0 lies in the frame.
    const float dx = 0.5f - static_cast<float>(this->width_) / 2.0f;
    const float dy = 0.5f - static_cast<float>(this->height_) / 2.0f;
    this->origin_x_ = dx * this->cos_ + dy * this->sin_ + w / 2.0f - 0.5f;
    this->origin_y_ = -dx * this->sin_ + dy * this->cos_ + h / 2.0f - 0.5f;
  }

  /// Size of the canvas.
  int width() const { return this->width_; }
  int height() const { return this->height_; }
  bool contains(const Zone &zone) const {
    return zone.x1 >= 0 && zone.y1 >= 0 && zone.x1 < zone.x2 && zone.y1 < zone.y2 && zone.x2 <= this->width_ &&
           zone.y2 <= this->height_;
  }
  /// The frame position of a canvas pixel, both counted between pixel centres.
  float frame_x(int x, int y) const {
    return this->origin_x_ + static_cast<float>(x) * this->cos_ + static_cast<float>(y) * this->sin_;
  }
  float frame_y(int x, int y) const {
    return this->origin_y_ - static_cast<float>(x) * this->sin_ + static_cast<float>(y) * this->cos_;
  }

 protected:
  float cos_;
  float sin_;
  float origin_x_;
  float origin_y_;
  int width_;
  int height_;
};

/// Adds the frame's colour at a position between pixels to @p rgb, times @p weight. Outside the frame it is black.
inline void add_sample(const Frame &frame, float x, float y, float weight, float *rgb) {
  const float floor_x = std::floor(x);
  const float floor_y = std::floor(y);
  const auto left = static_cast<int>(floor_x);
  const auto top = static_cast<int>(floor_y);
  const float part_x = x - floor_x;
  const float part_y = y - floor_y;
  for (int j = 0; j < 2; j++) {
    const float weight_y = weight * (j == 0 ? 1.0f - part_y : part_y);
    if (weight_y == 0.0f || top + j < 0 || top + j >= frame.height)
      continue;
    for (int i = 0; i < 2; i++) {
      const float pixel_weight = weight_y * (i == 0 ? 1.0f - part_x : part_x);
      if (pixel_weight == 0.0f || left + i < 0 || left + i >= frame.width)
        continue;
      const uint8_t *pixel = frame.data + (static_cast<size_t>(top + j) * frame.width + left + i) * 3;
      rgb[0] += pixel_weight * static_cast<float>(pixel[0]);
      rgb[1] += pixel_weight * static_cast<float>(pixel[1]);
      rgb[2] += pixel_weight * static_cast<float>(pixel[2]);
    }
  }
}

/// The source pixels of one output pixel, with a triangle filter that widens where the image shrinks. This is what
/// Pillow's resize(BILINEAR) does; picking single pixels instead drops the thin strokes of small digits.
struct Span {
  Span(int index, int source_size, int size) {
    const float scale = static_cast<float>(source_size) / static_cast<float>(size);
    this->reach = std::max(scale, 1.0f);
    this->centre = (static_cast<float>(index) + 0.5f) * scale;
    this->first = std::max(static_cast<int>(this->centre - this->reach + 0.5f), 0);
    this->last = std::min(static_cast<int>(this->centre + this->reach + 0.5f), source_size);
    float total = 0.0f;
    for (int i = this->first; i < this->last; i++)
      total += this->raw_weight(i);
    this->norm = total > 0.0f ? 1.0f / total : 0.0f;
  }
  float raw_weight(int i) const {
    return std::max(1.0f - std::fabs(static_cast<float>(i) + 0.5f - this->centre) / this->reach, 0.0f);
  }
  float weight(int i) const { return this->raw_weight(i) * this->norm; }

  float centre;
  float reach;
  float norm;
  int first;
  int last;  // one past the end
};

/// @brief Fills a width x height RGB888 window from a zone of the rotated frame.
/// @param row  Scratch space for width * 3 values.
/// @return false when the zone does not lie within the rotated frame.
inline bool cut_window(const Frame &frame, float degrees, const Zone &zone, uint8_t *window, int width, int height,
                       float *row) {
  const Rotation rotation(degrees, frame.width, frame.height);
  if (!rotation.contains(zone))
    return false;
  for (int y = 0; y < height; y++) {
    std::fill_n(row, static_cast<size_t>(width) * 3, 0.0f);
    const Span rows(y, zone.y2 - zone.y1, height);
    for (int x = 0; x < width; x++) {
      const Span columns(x, zone.x2 - zone.x1, width);
      for (int j = rows.first; j < rows.last; j++) {
        const float row_weight = rows.weight(j);
        for (int i = columns.first; i < columns.last; i++) {
          add_sample(frame, rotation.frame_x(zone.x1 + i, zone.y1 + j), rotation.frame_y(zone.x1 + i, zone.y1 + j),
                     row_weight * columns.weight(i), row + static_cast<size_t>(x) * 3);
        }
      }
    }
    uint8_t *out = window + static_cast<size_t>(y) * width * 3;
    for (int i = 0; i < width * 3; i++)
      out[i] = static_cast<uint8_t>(std::clamp(row[i] + 0.5f, 0.0f, 255.0f));
  }
  return true;
}

}  // namespace esphome::meter_window_reader
