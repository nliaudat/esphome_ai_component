// Runs counter_finder.h on the host for test_counter_finder.py: one job per call, from stdin to stdout.

#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#include "esphome/components/meter_window_finder/counter_finder.h"

using namespace esphome::meter_window_finder;

template<typename T> static T take() {
  T value{};
  if (fread(&value, sizeof(value), 1, stdin) != 1)
    exit(2);
  return value;
}
static std::vector<uint8_t> take_bytes(size_t size) {
  std::vector<uint8_t> data(size);
  if (fread(data.data(), 1, size, stdin) != size)
    exit(2);
  return data;
}
static Map take_map(const std::vector<uint8_t> &data) {
  const auto scale = take<float>();
  return {data.data(), scale, take<int>()};
}
static Counter take_counter() {
  Counter counter{};
  counter.degrees = take<float>();
  counter.x = take<float>();
  counter.y = take<float>();
  counter.width = take<float>();
  counter.height = take<float>();
  return counter;
}

int main(int argc, char **argv) {
#ifdef _WIN32
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  if (argc != 2)
    return 1;
  if (strcmp(argv[1], "view") == 0) {
    const int width = take<int>();
    const int height = take<int>();
    const auto pixels = take_bytes(static_cast<size_t>(width) * height * 3);
    const Frame frame{pixels.data(), width, height};
    auto scaler = std::make_unique<ViewScaler>();
    // A view's width of 0 means the whole frame; more views may follow.
    for (int count = take<int>(); count > 0; count--) {
      const Counter counter = take_counter();
      const int view_width = take<int>();
      const int view_height = take<int>();
      const int out_width = take<int>();
      const int out_height = take<int>();
      std::vector<uint8_t> out(static_cast<size_t>(out_width) * out_height * 3);
      const View view = view_width == 0 ? View::whole(frame) : View::around(counter, view_width, view_height);
      if (!scaler->scale(frame, view, out.data(), out_width, out_height))
        return 3;
      fwrite(out.data(), 1, out.size(), stdout);
    }
    return 0;
  }
  if (strcmp(argv[1], "locate") == 0) {
    const auto mask = take_bytes(CounterLocator::MASK_SIZE * CounterLocator::MASK_SIZE);
    const Map mask_map = take_map(mask);
    const auto box = take_bytes(CounterLocator::BOX_SIZE * CounterLocator::BOX_SIZE * CounterLocator::BOX_CHANNELS);
    const Map box_map = take_map(box);
    // The view the maps are of: around a counter, or the whole frame when its first width is 0.
    const Counter around = take_counter();
    const int view_width = take<int>();
    const int view_height = take<int>();
    auto locator = std::make_unique<CounterLocator>();
    Counter found{};
    if (!locator->locate(mask_map, box_map, view_width, view_height, found))
      return 0;
    if (around.width > 0.0f)
      found = View::around(around, view_width, view_height).to_frame(found);
    fwrite(&found, sizeof(found), 1, stdout);
    return 0;
  }
  if (strcmp(argv[1], "place") == 0) {
    const Counter counter = take_counter();
    const int width = take<int>();
    const int height = take<int>();
    Placement placement{};
    if (place_counter(counter, width, height, placement))
      printf("%d %d %d %d %d %d %d %d %.6f\n", placement.window_x, placement.window_y, placement.window_width,
             placement.window_height, placement.zone_x1, placement.zone_y1, placement.zone_x2, placement.zone_y2,
             static_cast<double>(placement.rotation));
    return 0;
  }
  if (strcmp(argv[1], "shrink") == 0) {
    const int width = take<int>();
    const int rows = take<int>();
    const int divisor = take<int>();
    const auto pixels = take_bytes(static_cast<size_t>(width) * rows * 3);
    std::vector<uint8_t> out(static_cast<size_t>(width / divisor) * (rows / divisor) * 3);
    shrink_rows(pixels.data(), width, rows, divisor, out.data());
    fwrite(out.data(), 1, out.size(), stdout);
    return 0;
  }
  if (strcmp(argv[1], "jpeg") == 0) {
    const auto data = take_bytes(take<int>());
    int width = 0;
    int height = 0;
    if (jpeg_size(data.data(), data.size(), width, height))
      printf("%d %d %d\n", width, height, decode_divisor(width, height));
    return 0;
  }
  return 1;
}
