// The device's code for the parts of a search between its models, built from the components' own headers, so that
// test_search.py can check search.py against it. One job per call, from stdin to stdout. The server does not use it.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#include "esphome/components/meter_reader_tflite/digit_boxes.h"

using namespace esphome::meter_reader_tflite_autoconfig;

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
static Counter take_counter() {
  Counter counter{};
  counter.degrees = take<float>();
  counter.x = take<float>();
  counter.y = take<float>();
  counter.width = take<float>();
  counter.height = take<float>();
  return counter;
}
static void put(const void *data, size_t size) { fwrite(data, 1, size, stdout); }

// A view of the picture, scaled to a model's input. A view width of 0 means the whole picture.
static int view() {
  const int width = take<int>();
  const int height = take<int>();
  const auto pixels = take_bytes(static_cast<size_t>(width) * height * 3);
  const Counter counter = take_counter();
  const int view_width = take<int>();
  const int view_height = take<int>();
  const int out_width = take<int>();
  const int out_height = take<int>();
  const Frame frame{pixels.data(), width, height};
  auto scaler = std::make_unique<ViewScaler>();
  std::vector<uint8_t> out(static_cast<size_t>(out_width) * out_height * 3);
  const View seen = view_width == 0 ? View::whole(frame) : View::around(counter, view_width, view_height);
  if (!scaler->scale(frame, seen, out.data(), out_width, out_height))
    return 3;
  put(out.data(), out.size());
  return 0;
}

// The counter in the finder's outputs, in the pixels of the picture. Writes nothing when there is none.
static int locate() {
  const auto mask = take_bytes(CounterLocator::MASK_SIZE * CounterLocator::MASK_SIZE);
  const auto mask_scale = take<float>();
  const auto mask_zero = take<int>();
  const auto box = take_bytes(CounterLocator::BOX_SIZE * CounterLocator::BOX_SIZE * CounterLocator::BOX_CHANNELS);
  const auto box_scale = take<float>();
  const auto box_zero = take<int>();
  // The view the maps are of: around a counter, or the whole picture when that counter has no width.
  const Counter around = take_counter();
  const int view_width = take<int>();
  const int view_height = take<int>();
  auto locator = std::make_unique<CounterLocator>();
  Counter found{};
  if (!locator->locate({mask.data(), mask_scale, mask_zero}, {box.data(), box_scale, box_zero}, view_width, view_height,
                       found))
    return 0;
  if (around.width > 0.0f)
    found = View::around(around, view_width, view_height).to_frame(found);
  put(&found, sizeof(found));
  return 0;
}

static int place() {
  const Counter counter = take_counter();
  const int width = take<int>();
  const int height = take<int>();
  Placement placement{};
  if (place_counter(counter, width, height, placement)) {
    printf("%d %d %d %d %.6f\n", placement.window_x, placement.window_y, placement.window_width,
           placement.window_height, static_cast<double>(placement.rotation));
  }
  return 0;
}

// The digit-box model's input for a window: where it lies, then the pixels.
static int digit_input() {
  const int width = take<int>();
  const int height = take<int>();
  const auto rotation = take<float>();
  const auto pixels = take_bytes(static_cast<size_t>(width) * height * 3);
  std::vector<uint8_t> input(static_cast<size_t>(DIGIT_INPUT_SIZE) * DIGIT_INPUT_SIZE * 3);
  std::vector<float> row(DIGIT_INPUT_SIZE * 3);
  DigitInput where{};
  if (!prepare_digit_input({pixels.data(), width, height}, rotation, input.data(), row.data(), where))
    return 3;
  put(&where, sizeof(where));
  put(input.data(), input.size());
  return 0;
}

static int zones() {
  static constexpr size_t CELLS = static_cast<size_t>(DIGIT_MAP_SIZE) * DIGIT_MAP_SIZE;
  const auto where = take<DigitInput>();
  const auto heat = take_bytes(CELLS);
  const auto heat_scale = take<float>();
  const auto heat_zero = take<int>();
  const auto box = take_bytes(CELLS * DIGIT_BOX_CHANNELS);
  const auto box_scale = take<float>();
  const auto box_zero = take<int>();
  auto locator = std::make_unique<DigitLocator>();
  Zone found[MAX_DIGITS];
  const int count =
      locator->locate({heat.data(), heat_scale, heat_zero}, {box.data(), box_scale, box_zero}, where, found);
  for (int i = 0; i < count; i++)
    printf("%d %d %d %d\n", found[i].x1, found[i].y1, found[i].x2, found[i].y2);
  return 0;
}

int main(int argc, char **argv) {
#ifdef _WIN32
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  if (argc != 2)
    return 1;
  if (strcmp(argv[1], "view") == 0)
    return view();
  if (strcmp(argv[1], "locate") == 0)
    return locate();
  if (strcmp(argv[1], "place") == 0)
    return place();
  if (strcmp(argv[1], "input") == 0)
    return digit_input();
  if (strcmp(argv[1], "zones") == 0)
    return zones();
  return 1;
}
