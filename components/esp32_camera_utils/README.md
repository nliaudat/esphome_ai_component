# ESP32 Camera Utils

A dedicated component for advanced image processing operations on ESP32, specifically designed to prepare images for AI models. It is auto-loaded and configured by `meter_reader_tflite`, so a meter reader configuration needs **no** `esp32_camera_utils:` block: set the rotation with `meter_reader_tflite: rotation:` and the sensor window with `esp32_camera: window:`. The options below are for a standalone use or an existing configuration; set the rotation in one place only.

## ✨ Features

- **esp_new_jpeg Integration**: Uses the v1.0.0+ library for efficient JPEG decoding.
- **Image Rotation**: Supports 0°/90°/180°/270° (hardware-accelerated) and arbitrary float angles via `enable_rotation`.
    - **JPEG**: Hardware-assisted rotation during decoding.
    - **Raw (RGB/Gray)**: Optimized software rotation.
- **Format Conversion**: Handles RGB888, RGB565, Grayscale, YUV422 (YUYV), and JPEG.
- **Cropping & Scaling**: Efficiently extracts zones and scales them to model input dimensions.
- **Normalization**: Converts standard pixel data to float32 (0.0-1.0) or int8/uint8 specific ranges.

## ⚙️ Configuration

Requires ESPHome **2026.12** or later. Windowing uses the native
[`esp32_camera` window API](https://esphome.io/components/esp32_camera.html), so
`esp32_camera_utils` no longer touches the sensor registers itself.

```yaml
esp32_camera:
  id: my_camera
  # ...
  resolution: 640x480
  pixel_format: JPEG
  # Preferred: hardware window (digital zoom), in `resolution` pixels.
  window:
    offset_x: 160
    offset_y: 80
    width: 320
    height: 240

esp32_camera_utils:
  id: camera_utils
  camera_id: my_camera # ID of the esp32_camera component

  # Global Rotation Setting (arbitrary float, clockwise degrees)
  # 0/90/180/270 are hardware-optimized; any other value uses software rotation.
  rotation: 90.0
  enable_rotation: true

  # Compatibility alias for esp32_camera.window. Do not set both.
  # camera_window:
  #   offset_x: 160
  #   offset_y: 80
  #   width: 320
  #   height: 240

  debug: false
```

### Window coordinates

Window coordinates are in the pixels of the `esp32_camera` `resolution`, **not**
the full sensor. This differs from older releases, which used full-sensor
coordinates. For example, with `resolution: 640x480`, a window of
`offset_x: 160, offset_y: 80, width: 320, height: 240` is valid, while a
full-sensor window such as `width: 1600` would be clamped.

A window must therefore fit inside `resolution`: `offset_x + width` and
`offset_y + height` are checked against it, and a window that reaches further is
rejected at build time (and reported by a warning at runtime). Because a
full-sensor window no longer fits a small `resolution`, digital zoom wants
`camera_resolution` at the sensor's full frame (`1600x1200` for the OV2640)
so that window numbers keep meaning sensor pixels.

Supported sensors: **OV2640** (JPEG output only), **OV3660**, **OV5640**,
**SC101IOT** and **SC030IOT**. The published frame size depends on the sensor:

| Sensor | Published frame |
|---|---|
| OV2640 | Window size, rounded to 16×8 JPEG blocks |
| OV3660 / OV5640 | Configured resolution (window is scaled down into it) |
| SC101IOT / SC030IOT | Configured resolution (window must equal it) |

`esp32_camera_utils.camera_window` is kept as a compatibility alias but is
deprecated; prefer `esp32_camera.window`. Setting both is a configuration
error.

## 🛠️ Internal Usage

The `ImageProcessor` class provides the core functionality:

```cpp
#include "esphome/components/esp32_camera_utils/image_processor.h"

// Configuration
ImageProcessorConfig config;
config.camera_width = 640;
config.camera_height = 480;
config.pixel_format = "JPEG";
config.model_width = 20;
config.model_height = 32;
config.model_channels = 3;
config.input_type = kInputTypeUInt8;
config.normalize = false;
config.rotation = ROTATION_90;

// Processing
ImageProcessor processor(config);
processor.process_zone_to_buffer(image, zone, output_buffer, size);
```

## 🧠 Memory & PSRAM

`esp32_camera_utils` is designed to run on devices **with or without PSRAM**. Large buffers are
allocated with `heap_caps_aligned_alloc(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)` and **automatically
fall back to internal RAM** when PSRAM is absent or exhausted. Never assume PSRAM exists — check
`heap_caps_get_free_size(MALLOC_CAP_SPIRAM)` before relying on the sizes below.

Expected heap consumption (per frame, peak):

| Source format | 640×480 example |
|---|---|
| JPEG decode output (RGB888) | ~921 KB |
| JPEG decode output (grayscale, 1 ch) | ~307 KB |
| Rotation scratch buffer | up to `w·h·ch` extra |
| Model input (float32) | `w·h·ch·4` |
| Model input (uint8/int8) | `w·h·ch` |

Key memory behaviors:

- **BufferPool**: model-input buffers ≤ 50 KB are pooled and reused across frames (no per-frame
  heap churn). Pool stats are logged when `debug: true` is set.
- **JPEG decode buffer**: allocated per frame with `jpeg_calloc_align()`; not pooled. With
  `meter_reader_tflite`'s `decoder_id`, the `camera_decoder` owns and reuses it instead. On very
  low-memory devices prefer `pixel_format: GRAYSCALE` or smaller resolutions.
- **RAII everywhere**: JPEG decoders (`jpeg_dec_close`), JPEG buffers (`jpeg_free_align`) and heap
  buffers (`heap_caps_free`) are all released automatically — no manual `free()` in user code.
- **Debug sensors**: enable `debug_memory: true` to expose `camera_buffer_size`,
  `camera_free_psram`, and the `camera_min_free_psram` / `camera_min_free_internal`
  "minimum free since boot" watermarks (useful to spot long-run fragmentation).

> **Tip for no-PSRAM boards**: keep JPEG resolution low (e.g. QVGA 320×240), use a grayscale model,
> and avoid arbitrary software rotation (0/90/180/270 are cheaper).

## 🔍 Debugging

Enable `debug: true` to see:
- Buffer allocation details
- JPEG decoding performance stats
- Rotation processing times
- Zone coordinate validations
