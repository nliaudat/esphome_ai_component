# Components copied from ESPHome pull requests

These components are submitted to [ESPHome](https://github.com/esphome/esphome) and are
still under review. Until they are merged, this repository ships a copy of each one, so a
configuration builds from this repository alone and does not change when a pull request is
updated.

Each folder is the `esphome/components/<name>` folder of the pull request head listed below,
copied on 2026-12-10 and updated on 2027-01-02. The copies build on ESPHome **2026.12.0** (tested on 2026.12.0b2).

| Component | Pull request | Commit |
|---|---|---|
| `tflite_model_source` | [#21282](https://github.com/esphome/esphome/pull/21282) | `dd4e195a9972` |
| `tflite_op_processor` | [#21283](https://github.com/esphome/esphome/pull/21283) | `c30e2ee7e3a8` |
| `tflite_memory_handler` | [#21284](https://github.com/esphome/esphome/pull/21284) | `e2d730adb1cb` |
| `tflite_output_processor` | [#21285](https://github.com/esphome/esphome/pull/21285) | `18b0af2a1066` |
| `tflite_model_loader` | [#24956](https://github.com/esphome/esphome/pull/24956) | `5d2093af6a83` |
| `tflite_model_debug` | [#21287](https://github.com/esphome/esphome/pull/21287) | `a48f4f6a05ba` |
| `tflite_model_io` | [#23037](https://github.com/esphome/esphome/pull/23037) | `f23731f4cee7` |
| `tflite_micro_runtime` | [#23267](https://github.com/esphome/esphome/pull/23267) | `4c404909c1d5` |
| `tflite_invoke_lock` | [#23455](https://github.com/esphome/esphome/pull/23455) | `433496980373` |
| `tflite_image` | [#23109](https://github.com/esphome/esphome/pull/23109) | `f545adf30ee6` |
| `tflite_detection` | [#23385](https://github.com/esphome/esphome/pull/23385) | `b0b045c153cb` |
| `tflite_segmentation` | [#23111](https://github.com/esphome/esphome/pull/23111) | `d0de55d31c88` |
| `tflite_pose` | [#23112](https://github.com/esphome/esphome/pull/23112) | `16d16b9f364c` |
| `tflite_tabular` | [#23113](https://github.com/esphome/esphome/pull/23113) | `d60a5c4576b2` |
| `tflite_audio_window` | [#24316](https://github.com/esphome/esphome/pull/24316) | `552a2d767cd6` |
| `tflite_audio_engine` | [#24317](https://github.com/esphome/esphome/pull/24317) | `37738133725f` |
| `tflite_audio` | [#24318](https://github.com/esphome/esphome/pull/24318) | `a201a5a588a1` |
| `tflite_wake_word` | [#24144](https://github.com/esphome/esphome/pull/24144) | `9ef83ec41c59` |
| `tflite_camera` | [#23211](https://github.com/esphome/esphome/pull/23211) | `54982db9b8e0` |
| `tflite_waveform` | [#23383](https://github.com/esphome/esphome/pull/23383) | `c557061c45cf` |
| `tflite_ctc` | [#23384](https://github.com/esphome/esphome/pull/23384) | `94af1f64f5a6` |
| `tflite_text` | [#23386](https://github.com/esphome/esphome/pull/23386) | `7b1278f97d84` |
| `camera`, `camera_encoder`, `camera_image` | [#22766](https://github.com/esphome/esphome/pull/22766) | `148f279693a1` |
| `camera_decoder` | [#22767](https://github.com/esphome/esphome/pull/22767) | `5f97d0c42691` |
| `gauge_needle_detector` | [#22985](https://github.com/esphome/esphome/pull/22985) | `1f5c7494dbb9` |
| `analog_gauge_reader` | [#22989](https://github.com/esphome/esphome/pull/22989) | `3d7018ce90c0` |
| `seven_segment_ocr` | [#22999](https://github.com/esphome/esphome/pull/22999) | `3d40ff8e8674` |
| `ssocr_reader` | [#23000](https://github.com/esphome/esphome/pull/23000) | `11fc590ebfe0` |
| `tflite_forecast` | [#24276](https://github.com/esphome/esphome/pull/24276) | `106186b13f86` |
| `espdl_runtime` | [#24798](https://github.com/esphome/esphome/pull/24798) | `c7212c01f587` |
| `espdl_image`, `image_fill` | [#24800](https://github.com/esphome/esphome/pull/24800) | `50322d88c7ba` |
| `const` | [#24799](https://github.com/esphome/esphome/pull/24799) | `de4d75a9786a` |
| `tflite_http_runtime` | [#24957](https://github.com/esphome/esphome/pull/24957) | `5506ec8743ee` |

`camera` and `camera_encoder` carry the same changes in #22766 and #22767; the copy is the
#22766 one.

## Using the copies or the pull requests

- [`tflite_internal_components.yaml`](../tflite_internal_components.yaml) builds from these copies. All
  the configurations of this repository include it.
- [`tflite_external_components.yaml`](../tflite_external_components.yaml) loads the components of the
  table above from their pull request heads. `tools/sync_esphome.py` generates it from the table. The
  heads do not carry the local changes below, so a build can fail.

## Local changes

- `gauge_needle_detector/gauge_needle_detector.cpp`: `sine_at()` reads the table directly
  (`memcpy_P` on ESP8266) instead of calling `progmem_load()`. That helper comes from
  [esphome#23899](https://github.com/esphome/esphome/pull/23899), which is not in 2026.12.
- `gauge_needle_detector/hough_transform.cpp`: a magnitude of 255 and more skips the square root.
- `camera_image/image.py`: the frame size comes from a local `_resolution_dimensions()`, as
  `esp32_camera.frame_size_dimensions()` is not in 2026.12.
- `camera_image/camera_image.cpp`: the image callback is a lambda, as `bind_method()` is not in 2026.12.
- `camera_decoder/esp32_camera_jpeg_decoder.cpp`: without a configured size, the output buffer also shrinks to
  the frame, as the camera window of the autoconfig changes the frame size at runtime.
- `tflite_http_runtime`: `README.md` is added.
- `camera/camera.h`: `create_image_reader()` uses `std::make_unique` instead of `new`.
- `tflite_forecast`: `CONF_HOURS`, `CONF_OUTPUTS`, `CONF_TARGET` and `CONF_VALUE` are defined in
  `__init__.py`, and the output kind is logged without `LOG_STR_LITERAL`. `README.md` is added.
- `tflite_audio_engine/__init__.py`: `RING_BUFFER_DURATION_SCHEMA` keeps `cv.All` with `cv.Range`, as
  `cv.time_period_range()` is not in 2026.12.
- `tflite_wake_word/__init__.py`: `CONF_ON_WAKE_WORD_DETECTED` is defined there, as
  `esphome.components.const` does not have it in 2026.12.
- Comments only: `tflite_op_processor/__init__.py`, `tflite_micro_runtime/tflite_micro_runtime.h` and
  `analog_gauge_reader/analog_gauge_reader.cpp`.

## Local only

- `espdl_runtime/README.md` and `PERFORMANCE.md` document the ESP-DL components.
- `tflite_wake_word` is the head of #24144 (the `micro_wake_word` drop-in, with the voice activity model and the
  `output_index` and `inference_interval` options), plus what that pull request leaves out: `DetectionEvent`
  callbacks (with `StringRef` pointers), trained languages, `get_model_by_id()`, `get_vad_state()` and `set_vad_enabled()`, the default
  probability cutoff, and the `USE_TFLITE_WAKE_WORD` and `USE_TFLITE_WAKE_WORD_VAD` defines.
- The audio side is three pull requests: `tflite_audio_window` (#24316, the detection window and the model input
  window), `tflite_audio_engine` (#24317, capture and features) and `tflite_audio` (#24318, the detector). They
  replace the single `tflite_audio` folder of #24144.
- `tflite_detection` is the head of #23385, with the YOLOv5 and YOLOv8 outputs; it contains #23110.
- `tflite_model_loader` is the head of #24956, which adds `HttpModel` to #21286 and contains it.
- `tflite_text` is the head of #23386, with the WordPiece tokenizer; it contains #23114.

## Not copied

The configurations do not use these, so they are still only in their pull requests:
the `micro_wake_word` pull requests ([#23387](https://github.com/esphome/esphome/pull/23387),
[#23454](https://github.com/esphome/esphome/pull/23454)) and the
`esp32_camera` window warning ([#22768](https://github.com/esphome/esphome/pull/22768)).

## Updating the copies

`python tools/sync_esphome.py --check` lists the pull requests that moved. Without `--check` it merges
their changes into the copies, keeping the local edits, and records the new commits. `--test` then
validates and compiles what has uncommitted changes. `--markers` writes a conflicting file with conflict
markers to resolve by hand. A pull request that adds or splits a component needs its row added by hand.

## When a pull request is merged

Remove its folder and its table row here, then run `python tools/sync_esphome.py`, so the build
uses the version in ESPHome. The merged version may differ from the copy (option names, defaults), so
check its documentation.
