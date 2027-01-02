// Host test of window_cut.h, run by test_window_cut.py.
//
// Without arguments it checks the geometry. With "cut" it cuts windows for the Python side: stdin holds a header
// (width, height, degrees, zone, window size) and an RGB888 frame, stdout gets the window.

#include "window_cut.h"

#include <cstdio>
#include <cstring>
#include <vector>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

using esphome::meter_window_reader::cut_window;
using esphome::meter_window_reader::Frame;
using esphome::meter_window_reader::Rotation;
using esphome::meter_window_reader::Zone;

static int failures = 0;

static void check(bool ok, const char *what) {
  if (!ok) {
    fprintf(stderr, "FAILED: %s\n", what);
    failures++;
  }
}

static int cut_from_stdin() {
#ifdef _WIN32
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  struct {
    int width, height;
    float degrees;
    Zone zone;
    int window_width, window_height;
  } head;
  if (fread(&head, sizeof(head), 1, stdin) != 1)
    return 2;
  std::vector<uint8_t> frame(static_cast<size_t>(head.width) * head.height * 3);
  std::vector<uint8_t> window(static_cast<size_t>(head.window_width) * head.window_height * 3);
  std::vector<float> row(static_cast<size_t>(head.window_width) * 3);
  if (fread(frame.data(), 1, frame.size(), stdin) != frame.size())
    return 2;
  if (!cut_window({frame.data(), head.width, head.height}, head.degrees, head.zone, window.data(), head.window_width,
                  head.window_height, row.data()))
    return 3;
  return fwrite(window.data(), 1, window.size(), stdout) == window.size() ? 0 : 2;
}

int main(int argc, char **argv) {
  if (argc > 1 && strcmp(argv[1], "cut") == 0)
    return cut_from_stdin();

  // 3 x 2 pixels numbered row by row; a zone of the frame's size copies them, turned clockwise.
  std::vector<uint8_t> data;
  for (uint8_t i = 0; i < 6; i++)
    data.insert(data.end(), {i, static_cast<uint8_t>(i + 50), static_cast<uint8_t>(i + 100)});
  const Frame frame{data.data(), 3, 2};
  struct Turn {
    float degrees;
    int width, height;
    uint8_t expected[6];
  };
  static constexpr Turn TURNS[] = {
      {0.0f, 3, 2, {0, 1, 2, 3, 4, 5}},   {90.0f, 2, 3, {3, 0, 4, 1, 5, 2}},  {180.0f, 3, 2, {5, 4, 3, 2, 1, 0}},
      {270.0f, 2, 3, {2, 5, 1, 4, 0, 3}}, {-90.0f, 2, 3, {2, 5, 1, 4, 0, 3}}, {360.0f, 3, 2, {0, 1, 2, 3, 4, 5}},
  };
  uint8_t window[18];
  float row[9];
  for (const auto &turn : TURNS) {
    const Rotation rotation(turn.degrees, 3, 2);
    check(rotation.width() == turn.width && rotation.height() == turn.height, "canvas size of a quarter turn");
    bool same = cut_window(frame, turn.degrees, {0, 0, turn.width, turn.height}, window, turn.width, turn.height, row);
    for (size_t i = 0; i < 6; i++)
      same &= window[i * 3] == turn.expected[i] && window[i * 3 + 1] == turn.expected[i] + 50 &&
              window[i * 3 + 2] == turn.expected[i] + 100;
    check(same, "pixels and colour order of a quarter turn");
  }

  static constexpr Zone OUTSIDE[] = {{-1, 0, 2, 2}, {0, -1, 2, 2}, {0, 0, 4, 2},
                                     {0, 0, 3, 3},  {2, 0, 2, 2},  {0, 1, 3, 1}};
  for (const auto &zone : OUTSIDE)
    check(!cut_window(frame, 0.0f, zone, window, 3, 2, row), "a zone outside the frame, or empty, is refused");
  return failures == 0 ? 0 : 1;
}
