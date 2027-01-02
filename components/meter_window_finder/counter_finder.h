#pragma once

// Finds a counter from the outputs of the meternet finder model, and works out how the reader has to look at it. A port
// of tools/finder_box.py of meternet. It needs no ESPHome header, so it is unit tested on the host.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "esphome/components/meter_window_reader/window_cut.h"

namespace esphome::meter_window_finder {

using meter_window_reader::Frame;
using meter_window_reader::Rotation;
using meter_window_reader::Span;
using meter_window_reader::Zone;

static constexpr float DEGREES = 180.0f / 3.14159265f;

/// A counter: its centre and size in pixels, and how far its wheels are turned clockwise.
struct Counter {
  float degrees;
  float x;
  float y;
  float width;
  float height;
};

/// A level or turned rectangle of a frame, seen as a picture of its own. Positions count from the pixels' corners.
struct View {
  float left;  // frame position of the view's top left corner
  float top;
  float cos;  // direction of the view's rows
  float sin;
  int width;
  int height;

  static View whole(const Frame &frame) { return {0.0f, 0.0f, 1.0f, 0.0f, frame.width, frame.height}; }
  static View around(const Counter &counter, int width, int height) {
    const float cos = std::cos(counter.degrees / DEGREES);
    const float sin = std::sin(counter.degrees / DEGREES);
    const float half_width = static_cast<float>(width) / 2.0f;
    const float half_height = static_cast<float>(height) / 2.0f;
    return {counter.x - cos * half_width + sin * half_height,
            counter.y - sin * half_width - cos * half_height,
            cos,
            sin,
            width,
            height};
  }
  /// A counter found in this view, in the pixels of the frame.
  Counter to_frame(const Counter &found) const {
    return {this->sin == 0.0f && this->cos == 1.0f ? found.degrees
                                                   : found.degrees + std::atan2(this->sin, this->cos) * DEGREES,
            this->left + this->cos * found.x - this->sin * found.y,
            this->top + this->sin * found.x + this->cos * found.y, found.width, found.height};
  }
};

/// Shrinks or stretches a view to the size of a model's input, as Pillow's resize(BILINEAR) does.
class ViewScaler {
 public:
  static constexpr int MAX_OUTPUT_WIDTH = 320;
  static constexpr int MAX_VIEW_WIDTH = 2048;
  // Rows of the view that one output row blends, for a view of up to MAX_VIEW_WIDTH rows and a 256 pixel input.
  static constexpr int MAX_ROWS = 20;

  /// @return false when the sizes are not supported.
  bool scale(const Frame &frame, const View &view, uint8_t *out, int width, int height) {
    if (width > MAX_OUTPUT_WIDTH || view.width > MAX_VIEW_WIDTH || view.width < 1 || view.height < 1 ||
        2 * view.height / height + 3 > MAX_ROWS)
      return false;
    int ready = 0;  // rows of the view narrowed so far
    for (int y = 0; y < height; y++) {
      const Span rows(y, view.height, height);
      for (; ready < rows.last; ready++) {
        if (ready >= rows.first)
          this->narrow_row_(frame, view, ready, width);
      }
      for (int i = 0; i < width * 3; i++) {
        float value = 0.0f;
        for (int j = rows.first; j < rows.last; j++)
          value += rows.weight(j) * static_cast<float>(this->rows_[j % MAX_ROWS][i]);
        *out++ = to_byte(value);
      }
    }
    return true;
  }

 protected:
  static uint8_t to_byte(float value) { return static_cast<uint8_t>(std::clamp(value + 0.5f, 0.0f, 255.0f)); }

  void narrow_row_(const Frame &frame, const View &view, int y, int width) {
    const uint8_t *row = this->view_row_;
    // Only the frame itself can be read in place: any other view may reach outside it.
    if (view.sin == 0.0f && view.cos == 1.0f && view.left == 0.0f && view.top == 0.0f && view.width == frame.width &&
        view.height == frame.height) {
      row = frame.data + static_cast<size_t>(y) * frame.width * 3;
    } else {
      sample_row(frame, view, y, this->view_row_);
    }
    uint8_t *out = this->rows_[y % MAX_ROWS];
    for (int x = 0; x < width; x++) {
      const Span columns(x, view.width, width);
      float red = 0.0f;
      float green = 0.0f;
      float blue = 0.0f;
      for (int i = columns.first; i < columns.last; i++) {
        const float weight = columns.weight(i);
        red += weight * static_cast<float>(row[i * 3]);
        green += weight * static_cast<float>(row[i * 3 + 1]);
        blue += weight * static_cast<float>(row[i * 3 + 2]);
      }
      *out++ = to_byte(red);
      *out++ = to_byte(green);
      *out++ = to_byte(blue);
    }
  }

  /// One row of the view, between the frame's pixels; black outside the frame.
  static void sample_row(const Frame &frame, const View &view, int y, uint8_t *out) {
    const float row = static_cast<float>(y) + 0.5f;
    for (int x = 0; x < view.width; x++, out += 3) {
      const float column = static_cast<float>(x) + 0.5f;
      const float frame_x = view.left + view.cos * column - view.sin * row;
      const float frame_y = view.top + view.sin * column + view.cos * row;
      if (frame_x < 0.0f || frame_y < 0.0f || frame_x >= static_cast<float>(frame.width) ||
          frame_y >= static_cast<float>(frame.height)) {
        out[0] = out[1] = out[2] = 0;
        continue;
      }
      const float floor_x = std::floor(frame_x - 0.5f);
      const float floor_y = std::floor(frame_y - 0.5f);
      const float part_x = frame_x - 0.5f - floor_x;
      const float part_y = frame_y - 0.5f - floor_y;
      const int left = std::max(static_cast<int>(floor_x), 0);
      const int right = std::min(static_cast<int>(floor_x) + 1, frame.width - 1);
      const uint8_t *upper = frame.data + static_cast<size_t>(std::max(static_cast<int>(floor_y), 0)) * frame.width * 3;
      const uint8_t *lower =
          frame.data + static_cast<size_t>(std::min(static_cast<int>(floor_y) + 1, frame.height - 1)) * frame.width * 3;
      for (int c = 0; c < 3; c++) {
        const float above = upper[left * 3 + c] * (1.0f - part_x) + upper[right * 3 + c] * part_x;
        const float below = lower[left * 3 + c] * (1.0f - part_x) + lower[right * 3 + c] * part_x;
        out[c] = to_byte(above * (1.0f - part_y) + below * part_y);
      }
    }
  }

  uint8_t rows_[MAX_ROWS][MAX_OUTPUT_WIDTH * 3];
  uint8_t view_row_[MAX_VIEW_WIDTH * 3];
};

/// A uint8 output of the finder with its quantization; the pixels' channels lie together.
struct Map {
  const uint8_t *data;
  float scale;
  int zero_point;

  float value(size_t index) const { return (static_cast<float>(this->data[index]) - this->zero_point) * this->scale; }
};

/// @brief Turns the finder's mask and votes into one rectangle.
///
/// Every cell votes for the counter's tilt and height. Its ends come from the mask, whose pieces are joined when they
/// lie in line, because glare breaks a counter into pieces.
class CounterLocator {
 public:
  static constexpr int INPUT_SIZE = 256;
  static constexpr int MASK_SIZE = 128;
  static constexpr int BOX_SIZE = 64;
  static constexpr int BOX_CHANNELS = 6;

  /// @param mask  MASK_SIZE x MASK_SIZE logits.
  /// @param box   BOX_SIZE x BOX_SIZE x BOX_CHANNELS: way to the centre (2), cosine and sine of the double tilt, and
  ///              logarithms of half the width and half the height.
  /// @param view_width, view_height  Size of the picture that was scaled to the input.
  /// @return false when there is no counter.
  bool locate(const Map &mask, const Map &box, int view_width, int view_height, Counter &counter) {
    const size_t start = this->largest_blob_(mask);
    if (this->blob_count_ < MIN_BLOB)
      return false;
    const uint16_t *blob = this->pixels_.data() + start;

    this->used_.fill(0);
    for (size_t i = 0; i < this->blob_count_; i++) {
      const int x = blob[i] % MASK_SIZE;
      const int y = blob[i] / MASK_SIZE;
      this->used_[y * BOX_SIZE / MASK_SIZE * BOX_SIZE + x * BOX_SIZE / MASK_SIZE] = 1;
    }
    const float tilt = std::atan2(this->median_vote_(box, 3), this->median_vote_(box, 2)) / 2.0f;
    const float half_height = std::exp(this->median_vote_(box, 5));
    const float cos = std::cos(tilt);
    const float sin = std::sin(tilt);

    float left, right, top, bottom;
    this->join_(mask, blob, cos, sin, half_height, left, right, top, bottom);
    const float middle = (left + right) / 2.0f;
    const float centre = (top + bottom) / 2.0f;
    // The percentiles leave out a little at each end; a counter is at least a pixel of the mask large.
    const float along = std::max((right - left) / 1.92f, 1.0f / MASK_SIZE);
    const float across = std::max((bottom - top) / 1.8f, 1.0f / MASK_SIZE);

    // Undo the squash of the picture to a square; the area stays exact.
    const float scale_x = static_cast<float>(view_width) / 2.0f;
    const float scale_y = static_cast<float>(view_height) / 2.0f;
    const float width_x = cos * along * scale_x;
    const float width_y = sin * along * scale_y;
    const float height_x = -sin * across * scale_x;
    const float height_y = cos * across * scale_y;
    const float half_width = std::hypot(width_x, width_y);
    counter.degrees = std::atan2(width_y, width_x) * DEGREES;
    counter.x = (cos * middle - sin * centre + 1.0f) * scale_x;
    counter.y = (sin * middle + cos * centre + 1.0f) * scale_y;
    counter.width = 2.0f * half_width;
    counter.height = 2.0f * std::fabs(width_x * height_y - width_y * height_x) / half_width;
    return true;
  }

 protected:
  static constexpr size_t PIXELS = static_cast<size_t>(MASK_SIZE) * MASK_SIZE;
  static constexpr size_t CELLS = static_cast<size_t>(BOX_SIZE) * BOX_SIZE;
  static constexpr size_t MIN_BLOB = 8;
  // Logit of 0.06, the mask level that is enough for a piece in line with the main one.
  static constexpr float LOW_LOGIT = -2.7515353f;

  /// Position of a mask pixel along (or across) a direction, from -1 to 1 over the picture.
  static float project(int pixel, float x, float y) {
    const float column = static_cast<float>(pixel % MASK_SIZE * 2 + 1) / MASK_SIZE - 1.0f;
    const float row = static_cast<float>(pixel / MASK_SIZE * 2 + 1) / MASK_SIZE - 1.0f;
    return column * x + row * y;
  }

  /// Lists the pixels of every connected piece of the mask, one piece after the other, and returns the largest one's
  /// start. Its size is left in blob_count_.
  size_t largest_blob_(const Map &mask) {
    for (size_t i = 0; i < PIXELS; i++)
      this->used_[i] = mask.data[i] > mask.zero_point ? 0 : 1;
    size_t best = 0;
    size_t end = 0;
    this->blob_count_ = 0;
    for (size_t i = 0; i < PIXELS; i++) {
      if (this->used_[i] != 0)
        continue;
      const size_t start = end;
      this->used_[i] = 1;
      this->pixels_[end++] = i;
      for (size_t next = start; next < end; next++) {
        const int pixel = this->pixels_[next];
        const int x = pixel % MASK_SIZE;
        if (x > 0)
          this->visit_(pixel - 1, end);
        if (x < MASK_SIZE - 1)
          this->visit_(pixel + 1, end);
        if (pixel >= MASK_SIZE)
          this->visit_(pixel - MASK_SIZE, end);
        if (pixel + MASK_SIZE < static_cast<int>(PIXELS))
          this->visit_(pixel + MASK_SIZE, end);
      }
      if (end - start > this->blob_count_) {
        this->blob_count_ = end - start;
        best = start;
      }
    }
    return best;
  }
  void visit_(int pixel, size_t &end) {
    if (this->used_[pixel] == 0) {
      this->used_[pixel] = 1;
      this->pixels_[end++] = pixel;
    }
  }

  /// Median of one channel over the cells marked in used_.
  float median_vote_(const Map &box, int channel) const {
    std::array<uint16_t, 256> counts{};
    size_t total = 0;
    for (size_t i = 0; i < CELLS; i++) {
      if (this->used_[i] != 0) {
        counts[box.data[i * BOX_CHANNELS + channel]]++;
        total++;
      }
    }
    const auto at = [&counts](size_t rank) {
      int value = 0;
      for (size_t seen = counts[0]; seen <= rank; seen += counts[value])
        value++;
      return value;
    };
    const float middle = static_cast<float>(at((total - 1) / 2) + at(total / 2)) / 2.0f;
    return (middle - static_cast<float>(box.zero_point)) * box.scale;
  }

  /// numpy.percentile() of sorted values.
  static float percentile(const float *sorted, size_t count, float percent) {
    const float rank = percent / 100.0f * static_cast<float>(count - 1);
    const auto below = static_cast<size_t>(rank);
    const size_t above = std::min(below + 1, count - 1);
    return sorted[below] + (sorted[above] - sorted[below]) * (rank - static_cast<float>(below));
  }

  /// The extent, along and across the counter, of the main piece and of the pieces in line with it. Gaps of up to the
  /// height of the strip are bridged.
  void join_(const Map &mask, const uint16_t *blob, float cos, float sin, float half_height, float &left, float &right,
             float &top, float &bottom) {
    float *along = this->along_.data();
    float *across = this->across_.data();
    size_t count = this->blob_count_;
    for (size_t i = 0; i < count; i++) {
      along[i] = project(blob[i], cos, sin);
      across[i] = project(blob[i], -sin, cos);
    }
    std::sort(along, along + count);
    std::sort(across, across + count);
    const float line = percentile(across, count, 50.0f);
    const float blob_left = percentile(along, count, 2.0f);
    const float blob_right = percentile(along, count, 98.0f);

    const float reach = 1.1f * half_height;
    const auto in_line = [&](size_t pixel) {
      return mask.value(pixel) > LOW_LOGIT && std::fabs(project(pixel, -sin, cos) - line) < reach;
    };
    size_t near = 0;
    for (size_t i = 0; i < PIXELS; i++)
      near += in_line(i) ? 1 : 0;
    if (near > 0) {
      count = 0;
      for (size_t i = 0; i < PIXELS; i++) {
        if (in_line(i))
          along[count++] = project(i, cos, sin);
      }
      std::sort(along, along + count);
      size_t first = std::min<size_t>(std::lower_bound(along, along + count, blob_left) - along, count - 1);
      size_t last = std::min<size_t>(std::lower_bound(along, along + count, blob_right) - along, count - 1);
      while (first > 0 && along[first] - along[first - 1] < 2.0f * half_height)
        first--;
      while (last < count - 1 && along[last + 1] - along[last] < 2.0f * half_height)
        last++;
      const float from = along[first];
      const float to = along[last];
      count = 0;
      for (size_t i = 0; i < PIXELS; i++) {
        const float position = project(i, cos, sin);
        if (position >= from && position <= to && in_line(i))
          across[count++] = project(i, -sin, cos);
      }
      std::sort(across, across + count);
      along += first;
    }
    // A few stray pixels must not move the edges.
    left = percentile(along, count, 2.0f);
    right = percentile(along, count, 98.0f);
    top = percentile(across, count, 5.0f);
    bottom = percentile(across, count, 95.0f);
  }

  std::array<uint8_t, PIXELS> used_;
  std::array<uint16_t, PIXELS> pixels_;
  std::array<float, PIXELS> along_;
  std::array<float, PIXELS> across_;
  size_t blob_count_{0};
};

/// Reads the size of a JPEG from its header. False when it has none.
inline bool jpeg_size(const uint8_t *data, size_t length, int &width, int &height) {
  // After the start marker come segments: 0xFF, a type, and a length that counts itself.
  for (size_t i = 2; i + 8 < length && data[i] == 0xFF;) {
    const uint8_t type = data[i + 1];
    if (type >= 0xC0 && type <= 0xC2) {
      height = data[i + 5] << 8 | data[i + 6];
      width = data[i + 7] << 8 | data[i + 8];
      return width > 0 && height > 0;
    }
    i += 2 + (data[i + 2] << 8 | data[i + 3]);
  }
  return false;
}

/// How far a frame is shrunk while it is decoded: the finder needs no more than about 1000 pixels. A divisor of
/// up to 8 always fits the strips of 8 or 16 rows that the JPEG library decodes.
inline int decode_divisor(int width, int height) {
  int divisor = 1;
  while (divisor < 8 && width / divisor > 1024 && width % (divisor * 16) == 0 && height % (divisor * 16) == 0)
    divisor *= 2;
  return divisor;
}

/// Shrinks rows of RGB888 pixels: every square of divisor x divisor pixels becomes its mean.
inline void shrink_rows(const uint8_t *in, int width, int rows, int divisor, uint8_t *out) {
  const size_t row_size = static_cast<size_t>(width) * 3;
  const uint32_t area = divisor * divisor;
  for (int y = 0; y + divisor <= rows; y += divisor, in += row_size * divisor) {
    for (int x = 0; x + divisor <= width; x += divisor) {
      for (int c = 0; c < 3; c++) {
        uint32_t sum = area / 2;
        for (int i = 0; i < divisor; i++) {
          for (int j = 0; j < divisor; j++)
            sum += in[row_size * i + (x + j) * 3 + c];
        }
        *out++ = sum / area;
      }
    }
  }
}

/// Side of the square close-up around a counter: twice its width, as the finder was trained on.
inline int close_up_size(const Counter &counter) {
  return std::clamp(static_cast<int>(std::lround(counter.width * 2.0f)), 16, ViewScaler::MAX_VIEW_WIDTH);
}

/// How the reader has to look at a counter.
struct Placement {
  int16_t window_x;  // camera window, in the pixels of the whole frame
  int16_t window_y;
  int16_t window_width;
  int16_t window_height;
  int16_t zone_x1;  // crop zone in the window, once that is turned
  int16_t zone_y1;
  int16_t zone_x2;
  int16_t zone_y2;
  float rotation;  // clockwise degrees that make the counter level
};

/// @brief Works out the camera window, the crop zone and the rotation for a counter.
/// @return false when the counter does not lie within the frame, or when much of it is outside.
inline bool place_counter(const Counter &counter, int frame_width, int frame_height, Placement &placement) {
  // An OV2640 window: whole JPEG blocks, from a multiple of four pixels.
  static constexpr int BLOCK_WIDTH = 16;
  static constexpr int BLOCK_HEIGHT = 8;
  static constexpr int STEP = 4;
  // Below this a turn moves the ends of a counter by a pixel or two, less than the blending of a turn costs.
  static constexpr float LEVEL_DEGREES = 0.3f;

  float rotation = std::remainder(-counter.degrees, 360.0f);
  const float quarter = std::round(rotation / 90.0f) * 90.0f;
  if (std::fabs(rotation - quarter) < LEVEL_DEGREES)
    rotation = quarter;

  const float cos = std::fabs(std::cos(rotation / DEGREES));
  const float sin = std::fabs(std::sin(rotation / DEGREES));
  // Room for the rounding of the window, and for the pixels blended at the edges.
  const float margin = std::max(counter.height / 4.0f, 8.0f);
  const float half_x = (counter.width * cos + counter.height * sin) / 2.0f + margin;
  const float half_y = (counter.width * sin + counter.height * cos) / 2.0f + margin;
  const auto fit = [](float from, float to, int block, int size, int16_t &offset, int16_t &length) {
    const int first = std::clamp(static_cast<int>(std::floor(from)), 0, size) / STEP * STEP;
    const int last = std::clamp(static_cast<int>(std::ceil(to)), 0, size);
    const int whole = std::min((last - first + block - 1) / block * block, size / block * block);
    offset = std::min(first, (size - whole) / STEP * STEP);
    length = whole;
    return last > first;
  };
  if (!fit(counter.x - half_x, counter.x + half_x, BLOCK_WIDTH, frame_width, placement.window_x,
           placement.window_width) ||
      !fit(counter.y - half_y, counter.y + half_y, BLOCK_HEIGHT, frame_height, placement.window_y,
           placement.window_height))
    return false;

  // The counter's centre on the canvas of the turned window.
  const Rotation canvas(rotation, placement.window_width, placement.window_height);
  const float turn_cos = std::cos(rotation / DEGREES);
  const float turn_sin = std::sin(rotation / DEGREES);
  const float dx = counter.x - placement.window_x - placement.window_width / 2.0f;
  const float dy = counter.y - placement.window_y - placement.window_height / 2.0f;
  const float x = dx * turn_cos - dy * turn_sin + canvas.width() / 2.0f;
  const float y = dx * turn_sin + dy * turn_cos + canvas.height() / 2.0f;
  placement.zone_x1 = std::max(static_cast<int>(std::lround(x - counter.width / 2.0f)), 0);
  placement.zone_y1 = std::max(static_cast<int>(std::lround(y - counter.height / 2.0f)), 0);
  placement.zone_x2 = std::min(static_cast<int>(std::lround(x + counter.width / 2.0f)), canvas.width());
  placement.zone_y2 = std::min(static_cast<int>(std::lround(y + counter.height / 2.0f)), canvas.height());
  placement.rotation = rotation;
  // A counter that is cut off would be read with digits missing.
  static constexpr float MIN_VISIBLE = 0.9f;
  return static_cast<float>(placement.zone_x2 - placement.zone_x1) >= counter.width * MIN_VISIBLE - 1.0f &&
         static_cast<float>(placement.zone_y2 - placement.zone_y1) >= counter.height * MIN_VISIBLE - 1.0f;
}

}  // namespace esphome::meter_window_finder
