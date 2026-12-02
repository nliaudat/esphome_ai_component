#pragma once

// Colour statistics of a decoded RGB888 frame. Kept free of ESPHome and ESP-IDF headers so that
// tests/components/esp32_camera_utils/frame_stats_check.cpp can run it on a host computer.

#include <cstddef>
#include <cstdint>

namespace esphome {
namespace esp32_camera_utils {

// Colour balance and brightness of the last decoded frame (0-255), to spot image problems such as a colour cast
struct FrameStats {
  bool valid{false};
  float mean_red{0.0f};
  float mean_green{0.0f};
  float mean_blue{0.0f};
  float brightness{0.0f};
};

// Mean R, G, B (as decoded, checked on the device with a fixed white balance) and luma of an RGB888 frame.
// Samples every 8th pixel in both directions, starting at 0: enough for a mean, and cheap compared to the decode.
inline FrameStats calculate_frame_stats(const uint8_t *rgb, int width, int height) {
  static constexpr int STEP = 8;
  FrameStats stats;
  if (rgb == nullptr || width <= 0 || height <= 0)
    return stats;
  uint64_t sum_b = 0, sum_g = 0, sum_r = 0;
  uint32_t count = 0;
  for (int y = 0; y < height; y += STEP) {
    const uint8_t *row = rgb + static_cast<size_t>(y) * static_cast<size_t>(width) * 3u;
    for (int x = 0; x < width; x += STEP) {
      const uint8_t *px = row + static_cast<size_t>(x) * 3u;
      sum_r += px[0];
      sum_g += px[1];
      sum_b += px[2];
      count++;
    }
  }
  stats.mean_red = static_cast<float>(sum_r) / count;
  stats.mean_green = static_cast<float>(sum_g) / count;
  stats.mean_blue = static_cast<float>(sum_b) / count;
  stats.brightness = 0.299f * stats.mean_red + 0.587f * stats.mean_green + 0.114f * stats.mean_blue;
  stats.valid = true;
  return stats;
}

}  // namespace esp32_camera_utils
}  // namespace esphome
