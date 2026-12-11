// Runnable check for calculate_frame_stats() (frame_stats.h).
// Run from the repository root:
//   g++ -std=c++20 -I components/esp32_camera_utils tests/components/esp32_camera_utils/frame_stats_check.cpp \
//     -o /tmp/frame_stats_check && /tmp/frame_stats_check

#include <cmath>
#include <cstdio>
#include <vector>

#include "frame_stats.h"

using esphome::esp32_camera_utils::calculate_frame_stats;

// Not assert(): the check must still fail when built with -DNDEBUG.
#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      std::fprintf(stderr, "FAILED line %d: %s\n", __LINE__, #cond);   \
      return 1;                                                        \
    }                                                                  \
  } while (0)

static bool near(float a, float b) { return std::fabs(a - b) < 1e-3f; }

int main() {
  // Uniform frame: the means are the pixel value, brightness is the luma of it.
  std::vector<uint8_t> uniform(16 * 16 * 3);
  for (size_t i = 0; i < uniform.size(); i += 3) {
    uniform[i] = 200;
    uniform[i + 1] = 100;
    uniform[i + 2] = 50;
  }
  auto s = calculate_frame_stats(uniform.data(), 16, 16);
  CHECK(s.valid);
  CHECK(near(s.mean_red, 200.0f) && near(s.mean_green, 100.0f) && near(s.mean_blue, 50.0f));
  CHECK(near(s.brightness, 0.299f * 200 + 0.587f * 100 + 0.114f * 50));

  // 10x9 frame (not a multiple of 8): samples are x in {0, 8} and y in {0, 8}, four pixels.
  // Only those four are set, so a wrong step or a missed edge row/column changes the means.
  std::vector<uint8_t> odd(10 * 9 * 3, 0);
  const int xs[] = {0, 8};
  const int ys[] = {0, 8};
  uint8_t value = 10;
  for (int y : ys) {
    for (int x : xs) {
      uint8_t *px = &odd[(static_cast<size_t>(y) * 10 + x) * 3];
      px[0] = value;  // red: 10, 20, 30, 40 -> mean 25
      px[1] = 0;
      px[2] = 255;  // blue: always 255
      value += 10;
    }
  }
  s = calculate_frame_stats(odd.data(), 10, 9);
  CHECK(s.valid);
  CHECK(near(s.mean_red, 25.0f) && near(s.mean_green, 0.0f) && near(s.mean_blue, 255.0f));

  // Invalid input gives an invalid result instead of a division by zero.
  CHECK(!calculate_frame_stats(nullptr, 16, 16).valid);
  CHECK(!calculate_frame_stats(uniform.data(), 0, 16).valid);
  CHECK(!calculate_frame_stats(uniform.data(), 16, -1).valid);

  std::puts("frame_stats_check: OK");
  return 0;
}
