# Meter Reader TFLite Component

`meter_reader_tflite` is the core component that orchestrates the AI meter reading process. It integrates the camera, TFLite (or ESP-DL) model, and image processing to deliver sensor readings.

Model configuration is handled by the **`tflite_micro_runtime`** component. You declare the model once in a `tflite_micro_runtime` entry and reference it by ID from `meter_reader_tflite`.

> **Note:** `model:` is a required **ID reference**. The old `model: "file.tflite"` string syntax has been removed — see [Migration from `tflite_micro_helper`](#migration-from-tflite_micro_helper) below.

`model:` can also name an [`espdl_image`](../espdl_runtime) entry, which runs an ESP-DL (`.espdl`) model (alpha; one file per chip). See the [performance comparison](../espdl_runtime/PERFORMANCE.md).

> **Requires ESPHome 2026.12 or later.**

## ⚙️ Configuration

### Recommended Setup (tflite_micro_runtime)

```yaml
# 1. Declare the model in tflite_micro_runtime (MULTI_CONF: a list)
tflite_micro_runtime:
  - id: my_digit_model
    model: "models/digit_recognizer_v40_quantized_integer_quant_uint8.tflite"
    # Input shape / arena size read from the model
    # Optional overrides:
    # tensor_arena_size: "110KB"
    # compressed: true      # smaller in flash, see "Compressed models" below

# 2. Reference the model by ID in meter_reader_tflite
meter_reader_tflite:
  id: my_meter_reader
  model: my_digit_model            # ← required ID reference to a tflite_micro_runtime entry
  camera_id: my_camera             # ID of esp32_camera component

  # Validator (optional but recommended)
  validator: my_validator

  # Optional Settings
  update_interval: 60s             # How often to process images
  confidence_threshold: 0.85       # Minimum confidence to publish

  # Debugging
  debug: false                     # Enable verbose logging
  debug_image: false               # Use embedded static image for testing

  # Sensors
  value_sensor: my_value_sensor
  confidence_sensor: my_confidence_sensor

  # Integration
  flash_light_controller: my_flash
  crop_zones_global: my_zones
  data_collector: my_collector
```

### Compressed models

`compressed: true` on a `tflite_micro_runtime` entry (default `false`) stores the
model in flash as a zlib stream. Loading the model inflates it into RAM (PSRAM
when available), checks the CRC32 of the result, and unloading frees the copy.

The trade-off is less flash against RAM for the whole model, plus a short delay
on each load. The build log prints both sizes
(`Compressed model '...': <before> -> <after> bytes of flash`). The inflate code
also takes some flash, so check that a small model still saves space.

### Model on an SD card

A `tflite_micro_runtime` model can also be read from a mounted filesystem, such as
an SD card, instead of being stored in flash. Use the `filesystem` source:

```yaml
tflite_micro_runtime:
  - id: my_digit_model
    model:
      type: filesystem
      path: /sdcard/models/digit_recognizer_v40_quantized_integer_quant_uint8.tflite
      file: models/digit_recognizer_v40_quantized_integer_quant_uint8.tflite
```

`path` is where the device reads the model; `/sdcard` is where `sd_mmc_card`
([n-serrette/esphome_sd_card](https://github.com/n-serrette/esphome_sd_card))
mounts the card. `file` is the same model on the build machine: the firmware
keeps only its path, size and CRC32, and the build still uses the file for the
operator check and the arena estimate.

The card must be mounted before the runtime loads the model (the runtime sets up
after components of default priority, so `sd_mmc_card` is ready). On load the file
size is checked first and the CRC32 afterwards, so a missing, different or corrupted
file fails with an error instead of being run. The model is copied into RAM (PSRAM
when available) while loaded. `compressed: true` cannot be combined with it.

The SD MMC driver needs the `fatfs` and `spiffs` IDF components and directory support, see
[`tests/components/meter_reader_tflite/test-sdcard.esp32-s3-idf.yaml`](../../tests/components/meter_reader_tflite/test-sdcard.esp32-s3-idf.yaml).

> `meter_reader_tflite` is a **consumer-driven** runtime user: it fills the input
> tensor itself. Model parameters it needs in code (`input_order`, `normalize`)
> are options on `meter_reader_tflite`; the rest (`tensor_arena_size`, `debug`)
> belong to the runtime entry. Image rotation is the `rotation` option (see below).
>
> The alternative is a **kind entry**: `tflite_image:` (or detection,
> segmentation, pose, tabular, text, audio) is the YAML key, auto-loads
> `tflite_micro_runtime` and supplies the input pipeline and output decoder. A
> `meter_reader_tflite` can reference such an entry by ID, but it would not use
> that pipeline, so the plain runtime entry above is the right choice here.

### Migration from `tflite_micro_helper`

The monolithic `tflite_micro_helper` entry has been replaced by the split TFLite components:

| Before | After |
|--------|-------|
| `tflite_micro_helper:` (list entry) | `tflite_micro_runtime:` (MULTI_CONF list) |
| `meter_reader_tflite: model: "file.tflite"` | `meter_reader_tflite: model: <runtime entry id>` |
| `debug: true` on the model entry | `debug: true` on the `tflite_micro_runtime` entry (auto-loads `tflite_model_debug`) |
| `tensor_arena_size` on the model entry | unchanged: still on the `tflite_micro_runtime` entry |

```yaml
# Before (tflite_micro_helper)
tflite_micro_helper:
  - id: my_digit_model
    model_type: image
    model: "digit_recognizer.tflite"

# After (tflite_micro_runtime) — `meter_reader_tflite: model: my_digit_model` is unchanged
tflite_micro_runtime:
  - id: my_digit_model
    model: "digit_recognizer.tflite"
```

> `tflite_micro_helper` was removed from this repository. `micro_wake_word` now uses the upstream self-contained component; `meter_reader_tflite` uses `tflite_micro_runtime`.

### Image Rotation

**Image Rotation**:
Rotation is the `rotation` option of `meter_reader_tflite`. It rotates the camera image by 90, 180, or 270 degrees, or by an arbitrary angle (e.g. `-13` to level a tilted digit row). Define crop zones on the rotated image. Arbitrary angles require a JPEG camera format and add roughly 0.3 s per reading on an ESP32-S3 with PSRAM; RAW formats (RGB888, RGB565, GRAYSCALE, YUV422) only support 0/90/180/270. This is useful if your camera is mounted sideways, upside down or slightly tilted.

```yaml
meter_reader_tflite:
  # ...
  rotation: 90.0 # clockwise degrees; 0/90/180/270 are hardware-optimized, other values use software rotation
```

The image processing is done by `esp32_camera_utils`, which `meter_reader_tflite` loads and configures itself, so no `esp32_camera_utils:` block is needed. An existing block still works, but set the rotation in one place only.

> [!IMPORTANT]
> **Important Note on "Link to HA"**:
> *   The `rotation` setting **ONLY affects the AI Meter Reader**. The AI will now "see" the image rotated.
> *   The **Live Camera View** in Home Assistant (Hassio) comes directly from the camera hardware/webserver, which typically **does NOT support 90-degree rotation** (only 180 flip/mirror).
> *   **Result**: Your HA view will remain sideways, but the AI should now correctly read the digits because it is processing the rotated version internally.

### Camera Window (digital zoom)

Windowing is configured on `esp32_camera` with the native `window:` key, not in `meter_reader_tflite`. The component reads the frame size from `esp32_camera.resolution` and the window, so nothing has to be repeated here:

```yaml
esp32_camera:
  id: my_camera
  resolution: 640x480
  window:
    offset_x: 160
    offset_y: 80
    width: 320
    height: 240

meter_reader_tflite:
  # camera_resolution: 640x480 # optional override of esp32_camera.resolution
```

Coordinates are in `resolution` pixels (not full-sensor pixels) and the window must fit inside the resolution. See [`esp32_camera_utils`](../esp32_camera_utils/README.md) for the per-sensor rules.

## 📷 Camera decoder (optional)

By default the component decodes JPEG frames itself. With `decoder_id` it uses a
[`camera_decoder`](https://github.com/esphome/esphome/pull/22767) instead, whose
output buffer can be reserved once at boot rather than allocated for every frame.

```yaml
camera_decoder:
  id: meter_decoder
  output_type: RGB888 # required
  width: 640 # largest expected frame
  height: 480

meter_reader_tflite:
  decoder_id: meter_decoder
```

Keep the decoder's `rotation` at 0 and set `rotation` on `meter_reader_tflite`.
A 90, 180 or 270 degree rotation and the preview still use the built-in decode.

## 🔀 Running other models

On a dual-core chip the meter reader runs inference in its own task, so another
model (`tflite_camera`, `tflite_image`, ...) can start while it runs. ESP-NN does
not allow two invocations at once; `tflite_micro_runtime` serializes them since
[esphome/esphome#23267](https://github.com/esphome/esphome/pull/23267) commits
`65d53dfdae` and `c49cafff54`, and a model on the main loop then waits for the
running one.
`micro_wake_word` has its own interpreter and is not covered.

Set `background_inference: false` to run inference on the main loop instead, for
example with an older runtime.

## 🎯 Autoconfig (alpha, optional)

An `autoconfig:` block finds the counter and its wheels in the camera picture and sets the window, the rotation and
the crop zones by itself. See [AUTOCONFIG.md](AUTOCONFIG.md). Without the block, nothing of it is compiled in.

## 🖼️ Preview

With `web_server`, `/preview` shows the last frame.

- **Setup Mode** (`generate_preview: true`, or the "Setup Mode (Preview)" switch):
  the flash stays on and the preview is the processed image with the crop boxes.
  The switch starts in the state set by the YAML.
- **Otherwise:** opening the page asks for the next processed frame, shown as the
  camera delivered it, without boxes. It appears after the next reading.

The frame size comes from `esp32_camera.resolution` and the camera window.
`camera_resolution` overrides the former.

## ⚙️ Configuration Reference

| Option | Type | Default | Description |
|---|---|---|---|
| `model` | ID | *required* | ID of the `tflite_micro_runtime` or [`espdl_image`](../espdl_runtime) entry |
| `camera_id` | ID | *required on ESP32* | ID of the `esp32_camera` |
| `validator` | ID | — | `value_validator` instance |
| `confidence_threshold` | float 0–1 | `0.85` | Minimum confidence to publish |
| `update_interval` | time | `60s` | Polling interval |
| `camera_resolution` | string | from `esp32_camera` | Override of `esp32_camera.resolution` |
| `input_order` | `RGB` / `BGR` / `GRAY` | derived | Channel order; defaults to `GRAY` for one input channel, `RGB` for three |
| `normalize` | bool | `false` | Scale float inputs to 0–1 |
| `frame_request_timeout` | ms | `15000` | Camera frame request timeout |
| `flash_light_controller` | ID | — | Flash control around each capture |
| `data_collector` | ID | — | Upload uncertain images |
| `collect_low_confidence` | bool | `true` | Feed low-confidence readings to the collector |
| `collect_min_global_confidence` | float 0–1 | `0.90` | Collector: global confidence floor |
| `collect_min_digit_confidence` | float 0–1 | `0.90` | Collector: per-digit confidence floor |
| `crop_zones_global` | ID | — | `globals` holding the crop-zone JSON |
| `value_sensor` / `confidence_sensor` | ID | — | Publish reading / confidence |
| `inference_logs` / `main_logs` | ID | — | Text sensors receiving logs |
| `decoder_id` | ID | — | `camera_decoder` (RGB888, no rotation) that decodes the frames |
| `background_inference` | bool | `true` | Run inference in its own task on dual-core chips |
| `generate_preview` | bool | `false` | Setup Mode: flash on, `/preview` with crop areas drawn |
| `show_crop_areas` | bool | `true` | Draw crop areas on the preview |
| `enable_flash_calibration` | bool | `false` | Enable flash calibration mode |
| `start_flash_calibration_button` | ID | — | Button that starts a flash calibration |
| `unload_button` / `reload_button` | ID | — | Buttons that unload / reload the model |
| `debug` | bool | `false` | Verbose component logging |
| `debug_image` | bool | `false` | Run inference on the bundled static image |
| `debug_image_out_serial` | bool | `false` | Dump the processed image to serial |
| `debug_camera` | bool | `false` | Verbose `esp32_camera_utils` logging |
| `debug_timing` | bool | `false` | Timing breakdowns |
| `debug_memory` | bool | `false` | Memory logging + diagnostic sensors |

> **Removed options:** `tensor_arena_size` moved to the `tflite_micro_runtime` entry. `input_type`, `input_channels`, `input_width`, `input_height`, `output_processing`, `scale_factor` and `invert` no longer exist on `meter_reader_tflite`: they are read from the model. `input_order` and `normalize` are accepted here because this component does its own preprocessing. To convert an old configuration, see [docs/migration.rst](../../docs/migration.rst) and [tools/migrate_config.html](../../tools/migrate_config.html).


## 📡 Sensor Configuration

To expose the results to Home Assistant:

```yaml
sensor:
  - platform: template
    name: "Meter Reading"
    id: meter_value

  - platform: template
    name: "Confidence"
    id: meter_confidence
    unit_of_measurement: "%"
```

### Frame diagnostics

To see the colour balance and brightness of each measured frame (0-255), link template sensors:

```yaml
meter_reader_tflite:
  frame_red_sensor: frame_red
  frame_green_sensor: frame_green
  frame_blue_sensor: frame_blue
  frame_brightness_sensor: frame_brightness
```

The controls package already provides these sensors, disabled by default in Home Assistant. A strong or changing colour cast, or very low brightness, points to an image problem rather than a crop zone or model problem. The values are only published when a full JPEG frame was decoded, so not in low-memory operation and not with RAW pixel formats (RGB888, RGB565, YUV422).

## 🔍 Debugging

Set `debug: true` to see detailed breakdown of:
- Pre-processing time
- Inference time
- Post-processing logic
- Zone-by-zone analysis
