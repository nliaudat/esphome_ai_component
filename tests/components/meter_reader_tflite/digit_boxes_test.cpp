// Runs digit_boxes.h on the host for test_digit_boxes.py: one job per call, from stdin to stdout.

#include <cstdio>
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

int main(int argc, char **argv) {
#ifdef _WIN32
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  if (argc != 2)
    return 1;
  if (strcmp(argv[1], "input") == 0) {
    const int width = take<int>();
    const int height = take<int>();
    const float rotation = take<float>();
    const auto pixels = take_bytes(static_cast<size_t>(width) * height * 3);
    std::vector<uint8_t> input(static_cast<size_t>(DIGIT_INPUT_SIZE) * DIGIT_INPUT_SIZE * 3);
    std::vector<float> row(DIGIT_INPUT_SIZE * 3);
    DigitInput place{};
    if (!prepare_digit_input({pixels.data(), width, height}, rotation, input.data(), row.data(), place))
      return 3;
    fwrite(&place, sizeof(place), 1, stdout);
    fwrite(input.data(), 1, input.size(), stdout);
    return 0;
  }
  if (strcmp(argv[1], "locate") == 0) {
    static constexpr size_t CELLS = static_cast<size_t>(DIGIT_MAP_SIZE) * DIGIT_MAP_SIZE;
    const auto place = take<DigitInput>();
    const auto heat = take_bytes(CELLS);
    const auto heat_scale = take<float>();
    const auto heat_zero = take<int>();
    const auto box = take_bytes(CELLS * DIGIT_BOX_CHANNELS);
    const auto box_scale = take<float>();
    const auto box_zero = take<int>();
    auto locator = std::make_unique<DigitLocator>();
    Zone zones[MAX_DIGITS];
    const int count =
        locator->locate({heat.data(), heat_scale, heat_zero}, {box.data(), box_scale, box_zero}, place, zones);
    fwrite(&count, sizeof(count), 1, stdout);
    fwrite(zones, sizeof(Zone), count, stdout);
    return 0;
  }
  return 1;
}
