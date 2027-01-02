# ESPHome Meter Reader TFLite Component

> General-purpose TensorFlow Lite Micro implementation with image processing support for ESPHome

[![ESPHome](https://img.shields.io/badge/ESPHome-Compatible-brightgreen)](https://esphome.io/)
[![Community Spotlight](https://img.shields.io/badge/ESPHome-Community%20Spotlight-blue)](https://esphome.io)
[![License](https://img.shields.io/badge/License-Apache%202.0%20OR%20MIT-blue)](https://github.com/nliaudat/esphome_ai_component)

> [!IMPORTANT]
> **This version needs ESPHome 2026.12.0 (or newer).** It is tested on 2026.12.0b3 (`pip install --pre esphome` until 2026.12.0 is released). The 2026.11 releases are not enough: `camera_image` fails there because [esphome#22334](https://github.com/esphome/esphome/pull/22334) is missing. See [Installation](#1-installation).

## 🚀 Overview

This project provides a robust, modular framework for running TensorFlow Lite Micro models on ESP32 devices within the ESPHome ecosystem. While originally designed for analog/digital meter reading, it is suitable for various computer vision tasks.

**New in v2.0:** The project has been refactored into modular components for better maintainability and reusability, and the components are committed to ESPHome (see the upstream PRs [#21282–#21288, #23037 and #23267](https://github.com/esphome/esphome/pulls?q=is%3Apr+author%3Anliaudat)).

### 🆕 Highlight: `meter_reader_tflite` sets itself up

The new [`autoconfig:`](./components/meter_reader_tflite/AUTOCONFIG.md) block (alpha) finds the counter and each of its
wheels, then sets the camera window, the rotation and the crop zones. Nothing to measure: press "Autoconfig".

*   **On a server** (`server_url`): for any board with PSRAM, the classic ESP32-CAM included. The board sends one picture
    over HTTP(S) to the public server or to [your own](./tools/autoconfig_server/README.md), and downloads no search model.
*   **On the device**: for an ESP32-S3 with 8 MB of PSRAM. The picture never leaves the board.

Start with [config.yaml](./config.yaml), and read [how it works](#autoconfig-no-crop-zones-to-measure-tflite-alpha)
(the public server receives your meter's picture).

### 🎯 Core Value Proposition
**"Turn any ESP32 Camera into a privacy-first, offline AI Meter Reader for ESPHome."**
Unlike other solutions that are standalone firmwares, this is a **native ESPHome component**, meaning you get all the power of the ESPHome ecosystem combined with edge AI:

*   **Broad Hardware Support**: Compatible with [many microcontrollers](https://esphome.io/components/) and camera boards (ESP32-CAM, ESP32-S3, Xiao, etc.).
*   **Infinite Extensibility**: Easily integrate with thousands of other [ESPHome components](https://esphome.io/) like **MQTT**, Displays, Time, or simple sensors.
*   **Native Control**: Native API, OTA updates, and simple YAML configuration come standard.

### 🚀 Reusable AI Core & Technical Excellence
Beyond just a meter reader, this project provides a robust foundation for **any** ESP32 AI project:

*   **`tflite_micro_runtime`**: A standalone, reusable TFLite Micro runtime supporting **image** (single-shot) and **audio** (streaming) model types, with local/remote model fetching, CRC32 verification, and configuration read from the model itself. `meter_reader_tflite` references a runtime entry by ID; the loader/debug/op/memory/output building blocks are auto-loaded.
*   **`espdl_image`** (alpha): runs ESP-DL (`.espdl`) models for `meter_reader_tflite`, as an alternative to TFLite Micro.
*   **Memory Safe & Optimized**: Written in modern **Safe C++**. We use `std::span`, zero-copy buffers, and `esp-nn` hardware acceleration to squeeze every drop of performance while preventing crashes and memory leaks.
*   **Production Ready**: Designed for 24/7 operation with robust error handling and watchdog protections.

## 📦 Components

The repository allows you to use specific components based on your needs:

### Core Reading Components

| Component | Description |
|-----------|-------------|
| **[meter_reader_tflite](./components/meter_reader_tflite)** | AI-powered meter reader using TensorFlow Lite models. Orchestrates capture, inference, and reporting for digital meters. An optional [`autoconfig:`](./components/meter_reader_tflite/AUTOCONFIG.md) block finds the crop zones by itself (alpha). |
| **[espdl_image](./components/espdl_runtime)** | Runs ESP-DL (`.espdl`) models for `meter_reader_tflite` (`model:`). Alpha. |
| **[ssocr_reader_runner](./components/ssocr_reader_runner)** | Seven-segment OCR reader on the upstream `camera_decoder` + `seven_segment_ocr`, with `value_validator` and `flash_light_controller` support. Reads digital displays without AI. |
| **[ssocr_reader_legacy](./components/ssocr_reader_legacy)** | The original self-contained SSOCR reader (bundled algorithm and `esp32_camera_utils` decoding). Kept for existing configurations. |
| **[analog_gauge_reader_runner](./components/analog_gauge_reader_runner)** | Analog dial/gauge reader on the upstream `camera_decoder` + `gauge_needle_detector`, with `value_validator` and `flash_light_controller` support. Reads pointer positions without AI. |
| **[analog_gauge_reader_legacy](./components/analog_gauge_reader_legacy)** | The original self-contained reader (bundled algorithms and `esp32_camera_utils` decoding). Kept for existing configurations. |

### Supporting Components

| Component | Description |
|-----------|-------------|
| **[value_validator](./components/value_validator)** | Robust validation engine for meter readings. Eliminates outliers, prevents impossible value jumps, and supports dial-aware digit correction when combined with `analog_gauge_reader_runner` (or the legacy reader). Outputs float values when either reader is active. Publishes a separate `validated_value_sensor` (only on accept) while the value_sensor is left unchanged on a rejected reading. |
| **[esp32_camera_utils](./components/esp32_camera_utils)** | Image processing helper, loaded by `meter_reader_tflite` itself: no `esp32_camera_utils:` block is needed. Powerful image processing utilities. Handles cropping, scaling, rotation (JPEG/Raw), and format conversion using `esp_new_jpeg` library. |
| **`tflite_micro_runtime`** | TFLite Micro runtime for **image** and **audio** models: tensor arena, op resolver, interpreter, input preprocessing and output post-processing. Declare one entry per model and reference it by ID. Fetched as an external component (see [Installation](#1-installation)). |
| **`tflite_model_loader`** / **`tflite_model_debug`** | Auto-loaded by `tflite_micro_runtime`. The loader resolves the model source (local, `github://`, `http(s)://`), and verifies it (CRC32); the debug helper adds the optional model debug sensors/text. |
| **`tflite_model_source`** / **`tflite_model_io`** / **`tflite_op_processor`** / **`tflite_memory_handler`** / **`tflite_output_processor`** | Auto-loaded building blocks of the runtime (source resolution, model file reading, operator registration/ESP-NN kernels, arena sizing, output decoding). |
| **`tflite_micro_helper`** (removed) | Legacy monolithic loader/runtime, deleted in v2.x. Image models now use `tflite_micro_runtime`; wake words use `tflite_wake_word`. Kept as [documentation](./docs/tflite_micro_helper.rst) only. |
| **[tflite_wake_word](./components/tflite_wake_word)** | Wake word detection with `micro_wake_word`'s YAML and model manifests on `tflite_audio` and `tflite_micro_runtime`, including the voice activity model and the multi-class and non-streaming models of #23387. ESPHome's `micro_wake_word` needs esp-tflite-micro 1.4.1 and does not build next to the runtime. Starts `voice_assistant` from an automation. See [docs](./docs/tflite_wake_word.rst). |
| **[tflite_http_runtime](./components/tflite_http_runtime)** | Runs a model that is not in the firmware: downloads it into PSRAM over HTTP(S), runs it and frees it ([sample](./config_sample_http_model.yaml)). |
| **[tflite_forecast](./components/tflite_forecast)** | Forecasts a floor heated room's temperature 1 to 48 hours ahead from 48 hours of history, with the [tiny-thermal-model](https://github.com/nliaudat/tiny-thermal-model) forecast model. Predicts only, controls nothing. |
| **[meter_window_finder](./components/meter_window_finder)** | Finds the counter in the whole camera frame and sets the camera window, crop zone and rotation of `meter_window_reader`. Its models are downloaded only for a search (alpha, [guide](./wiki/Whole%20Counter%20Reader.md), [sample](./config_sample_meter_window_finder.yaml)). |
| **[meter_window_reader](./components/meter_window_reader)** | Reads a whole mechanical counter from camera frames with `tflite_meter_window`: one crop zone around all the wheels, any rotation, with `value_validator`, `flash_light_controller` and `data_collector` support ([sample](./config_sample_meter_window_reader.yaml)). |
| **[tflite_meter_window](./components/tflite_meter_window)** | Reads a whole mechanical counter in one inference, from a 48 x 320 window: digits, confidence, and whether the reading needs a check. For the [meternet](https://github.com/nliaudat/meternet) reader ([sample](./config_sample_meter_window.yaml)). |
| **[flash_light_controller](./components/flash_light_controller)** | Manages flash light timing for optimal image capture conditions. |
| **[data_collector](./components/data_collector)** | **Active Learning** tool. Automatically collects "hard" images (low confidence) and uploads them to a server for training set improvement. |
| **[camera](./components/camera)** | Copy of the `camera` component with the additions of the camera PRs ([#22766](https://github.com/esphome/esphome/pull/22766), [#22767](https://github.com/esphome/esphome/pull/22767)). See [camera_layer_next](./docs/camera_layer_next.rst). |

### ESPHome Components (upstream pull requests)

These components are submitted to [ESPHome](https://github.com/esphome/esphome). Until their pull requests are merged, this repository ships a copy of each one in [`components/`](./components), taken from the pull request head listed in [components/VENDORED.md](./components/VENDORED.md), so they load from the same `source` as the project components (see [Installation](#1-installation)). Where two pull requests are listed, the second builds on the first. The components marked *not included* are not copied; load them with `source: github://pr#<number>` if you need them.

To update the copies from their pull requests, run `python tools/sync_esphome.py --test` (`--check` only lists the ones that moved). See [components/VENDORED.md](./components/VENDORED.md#updating-the-copies).

#### Camera

| Component | Pull request | Description |
|---|---|---|
| `camera_decoder` | [#22767](https://github.com/esphome/esphome/pull/22767) | JPEG decoder shared by camera consumers |
| `camera_image` | [#22766](https://github.com/esphome/esphome/pull/22766) | Camera frames as an `image` for displays |
| `esp32_camera` | [#22768](https://github.com/esphome/esphome/pull/22768) | Change: warns when a window extends past the resolution (*not included*) |

#### Readers without AI

| Component | Pull request | Description |
|---|---|---|
| `gauge_needle_detector` | [#22985](https://github.com/esphome/esphome/pull/22985) | Needle angle detection for analog dials |
| `analog_gauge_reader` | [#22989](https://github.com/esphome/esphome/pull/22989) | Reads analog dials from camera frames |
| `seven_segment_ocr` | [#22999](https://github.com/esphome/esphome/pull/22999) | Seven-segment digit recognition |
| `ssocr_reader` | [#23000](https://github.com/esphome/esphome/pull/23000) | Reads seven-segment displays from camera frames |

#### TFLite runtime

| Component | Pull request | Description |
|---|---|---|
| `tflite_model_source` | [#21282](https://github.com/esphome/esphome/pull/21282) | Model source resolution |
| `tflite_op_processor` | [#21283](https://github.com/esphome/esphome/pull/21283) | Operator table and resolver |
| `tflite_memory_handler` | [#21284](https://github.com/esphome/esphome/pull/21284) | PSRAM-aware tensor arena allocator |
| `tflite_output_processor` | [#21285](https://github.com/esphome/esphome/pull/21285) | Output post-processing |
| `tflite_model_loader` | [#21286](https://github.com/esphome/esphome/pull/21286), [#24956](https://github.com/esphome/esphome/pull/24956) | Model loader and CRC32 verification |
| `tflite_model_debug` | [#21287](https://github.com/esphome/esphome/pull/21287) | Debug logging for models |
| `tflite_model_io` | [#23037](https://github.com/esphome/esphome/pull/23037) | Model file reader |
| `tflite_invoke_lock` | [#23455](https://github.com/esphome/esphome/pull/23455) | Lock shared by every model invocation |
| `tflite_micro_runtime` | [#21288](https://github.com/esphome/esphome/pull/21288), [#23267](https://github.com/esphome/esphome/pull/23267) | Runtime core, then results and `on_result` |

#### TFLite model kinds

| Component | Pull request | Description |
|---|---|---|
| `tflite_image` | [#23109](https://github.com/esphome/esphome/pull/23109) | Image classification |
| `tflite_detection` | [#23110](https://github.com/esphome/esphome/pull/23110), [#23385](https://github.com/esphome/esphome/pull/23385) | Object detection; raw YOLOv5 and YOLOv8 outputs (#23385 *not included*) |
| `tflite_segmentation` | [#23111](https://github.com/esphome/esphome/pull/23111) | Pixel segmentation |
| `tflite_pose` | [#23112](https://github.com/esphome/esphome/pull/23112) | Keypoints |
| `tflite_tabular` | [#23113](https://github.com/esphome/esphome/pull/23113) | Feature vectors |
| `tflite_text` | [#23114](https://github.com/esphome/esphome/pull/23114), [#23386](https://github.com/esphome/esphome/pull/23386) | Text; on-device WordPiece tokenizer |
| `tflite_audio_window` | [#24316](https://github.com/esphome/esphome/pull/24316) | Detection window and model input window |
| `tflite_audio_engine` | [#24317](https://github.com/esphome/esphome/pull/24317) | Shared audio capture and feature extraction |
| `tflite_audio` | [#24318](https://github.com/esphome/esphome/pull/24318) | Wake word detection with streaming and windowed models |
| `tflite_wake_word` | [#24144](https://github.com/esphome/esphome/pull/24144) | `micro_wake_word` drop-in on `tflite_audio` |
| `tflite_forecast` | [#24276](https://github.com/esphome/esphome/pull/24276) | Room temperature forecast |
| `tflite_http_runtime` | [#24957](https://github.com/esphome/esphome/pull/24957) | Downloads a model into PSRAM only while it runs ([sample](./config_sample_http_model.yaml)) |
| `tflite_camera` | [#23211](https://github.com/esphome/esphome/pull/23211) | Runs an image model on camera frames |
| `tflite_waveform` | [#23383](https://github.com/esphome/esphome/pull/23383) | Waveform models |
| `tflite_ctc` | [#23384](https://github.com/esphome/esphome/pull/23384) | Greedy CTC decoding |
| `micro_wake_word` | [#23387](https://github.com/esphome/esphome/pull/23387), [#23454](https://github.com/esphome/esphome/pull/23454) | Changes: multi-class and non-streaming audio models; shared invoke lock (*not included*) |

### Legacy

| Component | Description |
|-----------|-------------|
| **[legacy_meter_reader_tflite](./components/legacy_meter_reader_tflite)** | The previous monolithic version, kept for backward compatibility. |

## 🏁 Quick Start

> [!IMPORTANT]
> **The project MUST be compiled after cloning locally.** The components ship as C++ source code, not pre-built binaries. After cloning the repository, install ESPHome and compile your configuration:

```bash
pip install esphome
esphome compile config.yaml
```

[config.yaml](./config.yaml) reads a meter on a Freenove ESP32-S3 with nothing to measure: a server finds the
counter and its wheels ([autoconfig](#autoconfig-no-crop-zones-to-measure-tflite-alpha)). Flash it, point the camera
at the meter and press "Autoconfig". It asks for ESPHome **2027.01.0** (built here with 2027.1.0-dev), and needs your
Wi-Fi entries in `secrets.yaml`.

> [!WARNING]
> By default the public server receives your meter's picture, serial number and surroundings included. To keep it at
> home, run [your own server](./tools/autoconfig_server/README.md) or use the search on the device.

### 1. Installation

> **ESPHome version: 2026.12.0 or newer** (the `esphome_min_version` in the configs; tested on 2026.12.0b3). `camera_image` ([#22766](https://github.com/esphome/esphome/pull/22766)) needs [esphome#22334](https://github.com/esphome/esphome/pull/22334) (`cg.static_buffer(psram=...)`), which is not in the 2026.11 releases: there it fails with `TypeError: static_buffer() got an unexpected keyword argument 'psram'`.

***A detailed procedure for setting up is available in [wiki/setup page](https://github.com/nliaudat/esphome_ai_component/wiki/Setup)***

Add the repository to your ESPHome configuration:

```yaml
external_components:
  - source: github://nliaudat/esphome_ai_component
```

That is all: no component list is needed. ESPHome only compiles the components your configuration uses, and each one loads what it needs (`meter_reader_tflite` brings `esp32_camera_utils`; `tflite_micro_runtime` brings the whole TFLite stack). The repository also ships copies of the components submitted to ESPHome (see [components/VENDORED.md](./components/VENDORED.md)); their copies of `camera` and `camera_encoder` replace ESPHome's built-in ones, which ESPHome reports as "External components are overriding built-in components".

### 2. Basic Configuration

#### Option A: AI-Powered Meter Reader (TFLite)

Model configuration is handled by the dedicated **`tflite_micro_runtime`** component — declare the model once there and reference it by ID:

```yaml
esp32_camera:
  id: my_camera
  name: "My Camera"
  resolution: 640x480
  pixel_format: JPEG

value_validator:
  id: my_validator
  allow_negative_rates: false
  max_absolute_diff: 300

# 1. Declare the model (input shape, arena size, ... read from the model)
tflite_micro_runtime:
  id: my_digit_model
  model: "models/digit_recognizer.tflite"   # local path, github://... or http(s)://...
  # compressed: true   # zlib in flash, inflated into RAM while loaded
  # Or read the model from an SD card instead of flash (see the note below):
  # model:
  #   type: filesystem
  #   path: /sdcard/models/digit_recognizer.tflite   # where the device reads it
  #   file: models/digit_recognizer.tflite           # the same file on the build machine

# 2. Reference the model by ID from the consumer component
meter_reader_tflite:
  id: my_meter_reader
  model: my_digit_model          # ← ID reference to the tflite_micro_runtime entry
  camera_id: my_camera
  validator: my_validator
  update_interval: 60s

  # Optional: Link to other components
  flash_light_controller: my_flash_controller
  crop_zones_global: my_crop_zones
```

> **Note:** `model:` must be an ID reference to a `tflite_micro_runtime` (or [`espdl_image`](./components/espdl_runtime)) entry; the old `model: "file.tflite"` string syntax inside `meter_reader_tflite` has been removed. Model parameters (input type/shape, `tensor_arena_size`, `output_processing`, ...) live on the runtime entry, and image rotation is the `rotation` option of `meter_reader_tflite`. See the [meter_reader_tflite README](./components/meter_reader_tflite) for details.

> **ESP-DL models (alpha):** replace the `tflite_micro_runtime` entry by an `espdl_image` entry with the same `id`, and use the `.espdl` file exported for your chip (the build refuses the other kind):
>
> ```yaml
> espdl_image:
>   - id: my_digit_model
>     model: "models/digit_recognizer_v43_esp32s3.espdl"   # ESP32-S3
> ```
>
> On an ESP32-S3, TFLite Micro was as fast or faster and used much less memory: see the [performance comparison](./components/espdl_runtime/PERFORMANCE.md).

> **Model storage:** by default the model is stored in flash. `compressed: true` stores it as a zlib stream and inflates it into RAM while loaded. A `type: filesystem` model is read from a mounted SD card (`sd_mmc_card` from [n-serrette/esphome_sd_card](https://github.com/n-serrette/esphome_sd_card), mounted at `/sdcard`); the firmware keeps only its path, size and CRC32, and a missing or different file fails to load. The two options cannot be combined. See [Compressed models](./components/meter_reader_tflite/README.md#compressed-models) and [Model on an SD card](./components/meter_reader_tflite/README.md#model-on-an-sd-card).

#### Option B: Seven-Segment OCR Reader (No AI)

The two `*_runner` readers use the camera components submitted to ESPHome, which this repository ships until they are merged:

```yaml
external_components:
  - source: github://nliaudat/esphome_ai_component

camera_decoder:
  id: my_decoder
  output_type: GRAYSCALE

value_validator:
  id: my_validator
  allow_negative_rates: false
  max_absolute_diff: 50

ssocr_reader_runner:
  id: my_ssocr
  camera_id: my_camera
  decoder_id: my_decoder
  validator: my_validator
  update_interval: 60s
  threshold_level: 128
  digit_count: 6          # 1 to 7
  crop_x: 100             # the crop must contain the digits only
  crop_y: 200
  crop_w: 300
  crop_h: 80
  value:
    name: "Meter reading"
```

#### Option C: Analog Gauge Reader (No AI)

```yaml
external_components:
  - source: github://nliaudat/esphome_ai_component

camera_decoder:
  id: my_decoder
  output_type: GRAYSCALE   # RGB888 is required for colour dials

value_validator:
  id: my_validator
  allow_negative_rates: true  # Analog gauges can go both ways
  max_absolute_diff: 100

analog_gauge_reader_runner:
  id: my_analog
  camera_id: my_camera
  decoder_id: my_decoder
  validator: my_validator
  update_interval: 60s
  value_sensor:
    name: "Gauge total"
  dials:
    - id: dial_1
      crop_x: 0
      crop_y: 0
      crop_w: 64
      crop_h: 64
      min_value: 0
      max_value: 10
      min_angle: 0
      max_angle: 360
```

#### Option D: Data Collector (Active Learning)

This optional component automatically uploads images when the model is unsure, helping you improve your model over time.

```yaml
data_collector:
  id: my_data_collector
  upload_url: "http://192.168.1.50:5123/api/upload/my_meter"
  # Optional: Secure your uploads
  # api_key: "change-me-to-a-secure-key"

meter_reader_tflite:
  # ... existing config ...
  data_collector: my_data_collector
  collect_low_confidence: true # Trigger upload on low confidence (uses min_global/digit_confidence)

  # Optional: Customize collection thresholds (defaults to 0.90)
  collect_min_global_confidence: 0.80
  collect_min_digit_confidence: 0.80
```

> [!NOTE]
> **Rotation behavior**: The `rotation` option of `meter_reader_tflite` only affects the AI processing. The internal webserver and Home Assistant live view will likely remain unrotated (sideways) as the camera hardware only supports 180° flips. This is normal behavior.

#### Option E: Whole-Counter Reader (TFLite, Alpha)

Reads all the wheels at once. It needs an ESP32-S3 with PSRAM, and has run on one real water meter so far.

**With automatic setup**, the board finds the counter in the picture by itself, so you measure no crop zone. Follow the [guide](./wiki/Whole%20Counter%20Reader.md), with [config_sample_meter_window_finder.yaml](./config_sample_meter_window_finder.yaml).

**By hand**, with one crop zone around the whole counter instead of one per digit:

```yaml
globals:
  - id: my_crop_zones
    type: std::string
    initial_value: '"[[120,200,520,260]]"'   # around all the wheels, no margin

meter_window_reader:
  - id: my_model
    reader_id: my_reader
    model: samples/models/meternet_reader_uint8.tflite
    tensor_arena_size: 1400KB
    camera_id: my_camera
    crop_zones_global: my_crop_zones
    update_interval: 60s
    value:
      name: "Meter reading"
```

Setting the zone, options and accuracy: [meter_window_reader](./components/meter_window_reader/README.md).

#### Autoconfig: no crop zones to measure (TFLite, Alpha)

For the digit-by-digit reader, `meter_reader_tflite`. An `autoconfig:` block finds the counter in the whole camera
picture, sets the camera's window around it, and gives the reader one crop zone per wheel. It has been tried on one
water meter.

![One zone per wheel, found by the autoconfig](./components/meter_reader_tflite/images/window_zones.png)

The search runs in one of two places; reading the meter always runs on the device.

**On a server** (the default of [config.yaml](./config.yaml)), for any board with PSRAM. It has been tried on an
ESP32-S3 and on a classic ESP32 (AI-Thinker ESP32-CAM).

```yaml
meter_reader_tflite:
  camera_id: my_camera
  # ... model and the rest of the reader
  autoconfig:
    server_url: https://autoconfig-server-7kxkkhmjga-ew.a.run.app   # or your own
```

The public server has a fair-use limit (10 searches an hour from one address, 200 a day in all) and no promise of
availability. [Run your own](./tools/autoconfig_server/README.md) with Docker or on Cloud Run.

**On the device**, for an ESP32-S3 with 8 MB of PSRAM. The picture stays at home.

```yaml
meter_reader_tflite:
  camera_id: my_camera
  # ... model and the rest of the reader
  autoconfig:
    finder_model_id: my_finder_model       # three tflite_http_runtime models, downloaded for a search only
    updown_model_id: my_updown_model
    digitbox_model_id: my_digitbox_model
```

Both need an OV2640 with `resolution: 1600x1200` (or `800x600`) and no `window:`. A counter tilted within 5 degrees
of a quarter turn is read at exactly 0, 90, 180 or 270 degrees.

**Light the meter well, also for the search.** In dim light the search can draw loose crop zones, and the readings are
then wrong or rejected by `value_validator`. Improve the light and press "Autoconfig" again.

Full setup, options and failure messages: [AUTOCONFIG.md](./components/meter_reader_tflite/AUTOCONFIG.md), with
[config_prokyber_s3_autoconfig.yaml](./config_prokyber_s3_autoconfig.yaml) for the search on the device.

### 3. Runtime Configuration (Home Assistant)

Most parameters are now exposed to Home Assistant for real-time adjustment without recompiling:

*   **Calibration**: Camera Window (Offset X/Y, Width, Height)
*   **Timing**: Flash Pre/Post times, Update Interval
*   **Debug**: Toggle debug logging and image generation
*   **Settings**: Meter units and thresholds

These entities normally appear under the device in Home Assistant.


## 🧪 Test Configurations

The configurations at the repository root exercise the components together. The upstream components they load come from open PRs, so they follow those branches.

| Configuration | What it tests |
|---|---|
| [config.yaml](./config.yaml) | `meter_reader_tflite` with the server [autoconfig](#autoconfig-no-crop-zones-to-measure-tflite-alpha), `camera_decoder` ([#22767](https://github.com/esphome/esphome/pull/22767)), `value_validator` and a flash light. Search on the device and hand-typed zones are commented out in it. |
| [config_analog_gauge_reader_test.yaml](./config_analog_gauge_reader_test.yaml) | `meter_reader_tflite` and the upstream `analog_gauge_reader` ([#22989](https://github.com/esphome/esphome/pull/22989)) |
| [config_ssocr_test.yaml](./config_ssocr_test.yaml) | The upstream `ssocr_reader` ([#23000](https://github.com/esphome/esphome/pull/23000)) |
| [config_audio_test.yaml](./config_audio_test.yaml) | Audio: wake word detection with `tflite_audio` ([#23115](https://github.com/esphome/esphome/pull/23115)) |

The upstream readers do not take `value_validator` or `flash_light_controller`; use the `*_runner` readers when you need them.

## ✨ Key Features

- **🤖 TensorFlow Lite Micro**: Full TFLite Micro runtime support (with operators detection and auto loading)
- **📷 Camera Integration**: State of the art ESP32 camera integration with TrackedBuffer for better memory management and windowing for OV2640 like camera
- **🖼️ Image Preprocessing**: Automatic cropping, scaling, and format conversion
- **⚡ Optimized Performance**: ESP-NN accelerated operations
- **🎯 Multi-Zone Processing**: Process multiple regions of interest
- **🔧 Flexible Configuration**: Support for various model types and input formats
- **🐛 Advanced Debugging**: Real-time image analysis and model output inspection
- **🔄 Image Rotation**: 0°/90°/180°/270° (hardware-optimized) and arbitrary float angles on both JPEG and Raw formats (via `esp32_camera_utils`).

## 🎯 Use Cases

### Meter Reading
- Water, electricity, gas meter digit recognition
- Analog gauge reading
- Digital display extraction

### Computer Vision Applications
- **Object Detection**: Identify objects in camera frames
- **Image Classification**: Categorize images into classes
- **Anomaly Detection**: Detect unusual patterns or events
- **Quality Control**: Inspect products or components

## 🔍 Troubleshooting

### Common Issues

**❌ Model loading fails**
- **Cause**: Tensor arena size is too small.
- **Solution**: Increase `tensor_arena_size` on the `tflite_micro_runtime` entry (estimated from the model by default).
```yaml
tflite_micro_runtime:
  id: my_digit_model
  model: "models/digit_recognizer.tflite"
  tensor_arena_size: "768KB"
```

**❌ Poor inference results**
- **Cause**: Input image poor quality or wrong crop.
- **Solution**: Enable debug mode to see what the model actually "sees".
```yaml
meter_reader_tflite:
  debug: true
```

**❌ Wrong readings after an autoconfig**
- **Cause**: Too little light, often with crop zones much larger than the digits.
- **Solution**: Check the camera picture while the flash is on, improve the light, then press "Autoconfig" again.

**❌ Every image produces the same reading (e.g. `88888` or `00000`)**
- **Cause**: The ESP-NN optimized kernels shipped with `esp-nn` < 1.4.0 had correctness bugs on ESP32-S3 (3x3 conv im2col, depthwise conv, fully-connected, MEAN, softmax), which made some quantized uint8 digit models return a constant class ([issue #196](https://github.com/nliaudat/esphome_ai_component/issues/196)).
- **Fixed**: the TFLite runtime now pins `espressif/esp-tflite-micro` v1.4.4 + `espressif/esp-nn` v1.6.0, and the S3 board files no longer force the ANSI C kernels. Update the component and rebuild (the sdkconfig is regenerated automatically).
- **Fallback**: if you pin an older esp-nn yourself (or want a bit-exact reference run), force the ANSI C kernels — slower, but unaffected by the S3 asm bugs:
```yaml
esp32:
  framework:
    sdkconfig_options:
      CONFIG_NN_ANSI_C: "y"
      CONFIG_NN_OPTIMIZED: "n"
```

**❌ Camera frame issues**
- **Cause**: Low memory or bandwidth issues.
- **Solution**: Lower resolution or framerate in `esp32_camera`.

**❌ `invalid frame` errors, or black / truncated images with a camera window**
- **Cause**: The camera window is measured in `esp32_camera.resolution` pixels and is clamped to the frame, so a window larger than the configured resolution does not crop the way it is written.
- **Solution**: Raise `resolution` so the window fits (e.g. for a `832x624` window), or set `resolution` to the full sensor frame when you want window numbers to keep meaning sensor pixels:
```yaml
esp32_camera:
  resolution: 1024x768
```

### Performance Tips
1. **Use quantized models** (int8) for better performance
2. **ESP-NN kernels**: the optimized kernels are enabled by default and are correct with the pinned `esp-nn` v1.6.0 (`tflite_micro_runtime`); the ANSI C kernels are only a debugging fallback (see Troubleshooting)
3. **Use appropriate tensor_arena_size** (already calculated per model)

## 🔄 Backward Compatibility

**Migrating an old configuration:** open [tools/migrate_config.html](./tools/migrate_config.html) in a browser (it runs offline), paste your YAML and press Convert. [docs/migration.rst](./docs/migration.rst) lists every change.

If you need to use the old version, specify the legacy component:

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/nliaudat/esphome_ai_component
      ref: main
    components: [legacy_meter_reader_tflite]
```

## 🧠 Optimized Models

New optimized models are available for digit recognition that significantly improve performance:

*   **Source**: [nliaudat/digit_recognizer](https://github.com/nliaudat/digit_recognizer)
*   **Performance**: Capable of full image processing and 8-digit inference in **less than 60 ms** [esp32-S3] (1150 ms for legacy esp32) on v3 model.

These models are recommended for faster response times and lower power consumption.

## 📄 License

Licensed under either of:

    Apache License, Version 2.0 (LICENSE-APACHE or http://www.apache.org/licenses/LICENSE-2.0)
    MIT license (LICENSE-MIT or http://opensource.org/licenses/MIT)

at your option.
