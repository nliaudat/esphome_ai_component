# Components copied from ESPHome pull requests

These components are submitted to [ESPHome](https://github.com/esphome/esphome) and are
still under review. Until they are merged, this repository ships a copy of each one, so a
configuration builds from this repository alone and does not change when a pull request is
updated.

Each folder is the `esphome/components/<name>` folder of the pull request head listed below,
copied on 2026-12-10. The copies build on ESPHome **2026.12.0** (tested on 2026.12.0b2).

| Component | Pull request | Commit |
|---|---|---|
| `tflite_model_source` | [#21282](https://github.com/esphome/esphome/pull/21282) | `b1d442550263` |
| `tflite_op_processor` | [#21283](https://github.com/esphome/esphome/pull/21283) | `20f800211020` |
| `tflite_memory_handler` | [#21284](https://github.com/esphome/esphome/pull/21284) | `f8ef8731c416` |
| `tflite_output_processor` | [#21285](https://github.com/esphome/esphome/pull/21285) | `5ffdf2fedda3` |
| `tflite_model_loader` | [#21286](https://github.com/esphome/esphome/pull/21286) | `7e9ec6ce5017` |
| `tflite_model_debug` | [#21287](https://github.com/esphome/esphome/pull/21287) | `8662d4e26fb2` |
| `tflite_model_io` | [#23037](https://github.com/esphome/esphome/pull/23037) | `008a7c6e209f` |
| `tflite_micro_runtime` | [#23267](https://github.com/esphome/esphome/pull/23267) | `81c55b1027ec` |
| `tflite_invoke_lock` | [#23455](https://github.com/esphome/esphome/pull/23455) | `0eac0a7ad6da` |
| `tflite_image` | [#23109](https://github.com/esphome/esphome/pull/23109) | `d8e008b8d313` |
| `tflite_detection` | [#23110](https://github.com/esphome/esphome/pull/23110) | `2134d89db7b0` |
| `tflite_segmentation` | [#23111](https://github.com/esphome/esphome/pull/23111) | `b40492dcd1e4` |
| `tflite_pose` | [#23112](https://github.com/esphome/esphome/pull/23112) | `79ac22d7640e` |
| `tflite_tabular` | [#23113](https://github.com/esphome/esphome/pull/23113) | `a565e99826e3` |
| `tflite_audio` | [#23115](https://github.com/esphome/esphome/pull/23115) | `995c495a22e7` |
| `tflite_camera` | [#23211](https://github.com/esphome/esphome/pull/23211) | `ed0c2fcbd229` |
| `tflite_waveform` | [#23383](https://github.com/esphome/esphome/pull/23383) | `1d41ccdd5669` |
| `tflite_ctc` | [#23384](https://github.com/esphome/esphome/pull/23384) | `86ddb0efa207` |
| `tflite_text` | [#23386](https://github.com/esphome/esphome/pull/23386) | `765efd2e600c` |
| `camera`, `camera_encoder`, `camera_image` | [#22766](https://github.com/esphome/esphome/pull/22766) | `c2c7f94917b9` |
| `camera_decoder` | [#22767](https://github.com/esphome/esphome/pull/22767) | `b2d46b947c91` |
| `gauge_needle_detector` | [#22985](https://github.com/esphome/esphome/pull/22985) | `86086350a65d` |
| `analog_gauge_reader` | [#22989](https://github.com/esphome/esphome/pull/22989) | `bbd898e801bb` |
| `seven_segment_ocr` | [#22999](https://github.com/esphome/esphome/pull/22999) | `0bb521f5defd` |
| `ssocr_reader` | [#23000](https://github.com/esphome/esphome/pull/23000) | `a2ef1cab9960` |

`camera` and `camera_encoder` carry the same changes in #22766 and #22767; the copy is the
#22766 one.

## Local changes

- `gauge_needle_detector/gauge_needle_detector.cpp`: `sine_at()` reads the table directly
  (`memcpy_P` on ESP8266) instead of calling `progmem_load()`. That helper comes from
  [esphome#23899](https://github.com/esphome/esphome/pull/23899), which is not in 2026.12.

## Local only

- `micro_wake_word`: a drop-in replacement for ESPHome's component, built on `tflite_audio`.
  It has no pull request. Its YAML and the C++ interface `voice_assistant` uses are upstream's
  (2026.12), with the `output_index` and `inference_interval` options of #23387. The
  `tflite_audio` copy carries what it needs: per-model output index, inference interval,
  voice activity gate, detection callback, the arena retry at twice the size, and the engine's
  `ring_buffer_duration` and `task_core`; the runtime has `set_arena_prefer_internal()`.

## Not copied

The configurations do not use these, so they are still only in their pull requests:
the `micro_wake_word` pull requests ([#23387](https://github.com/esphome/esphome/pull/23387),
[#23454](https://github.com/esphome/esphome/pull/23454)), the `tflite_audio` options
([#23647](https://github.com/esphome/esphome/pull/23647)), the YOLO decoding of
`tflite_detection` ([#23385](https://github.com/esphome/esphome/pull/23385)) and the
`esp32_camera` window warning ([#22768](https://github.com/esphome/esphome/pull/22768)).

## When a pull request is merged

Remove its folder here and its name from the `components:` lists, so the build uses the
version in ESPHome. The merged version may differ from the copy (option names, defaults), so
check its documentation.
