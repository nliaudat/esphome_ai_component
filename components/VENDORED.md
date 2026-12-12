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
| `tflite_memory_handler` | [#21284](https://github.com/esphome/esphome/pull/21284) | `be6ec34d5073` |
| `tflite_output_processor` | [#21285](https://github.com/esphome/esphome/pull/21285) | `5ffdf2fedda3` |
| `tflite_model_loader` | [#21286](https://github.com/esphome/esphome/pull/21286) | `f77f2030202c` |
| `tflite_model_debug` | [#21287](https://github.com/esphome/esphome/pull/21287) | `8662d4e26fb2` |
| `tflite_model_io` | [#23037](https://github.com/esphome/esphome/pull/23037) | `008a7c6e209f` |
| `tflite_micro_runtime` | [#23267](https://github.com/esphome/esphome/pull/23267) | `0d16bf97a26a` |
| `tflite_invoke_lock` | [#23455](https://github.com/esphome/esphome/pull/23455) | `a5d22bd4662a` |
| `tflite_image` | [#23109](https://github.com/esphome/esphome/pull/23109) | `d2d368a83387` |
| `tflite_detection` | [#23385](https://github.com/esphome/esphome/pull/23385) | `0ca6f8af3722` |
| `tflite_segmentation` | [#23111](https://github.com/esphome/esphome/pull/23111) | `d9c54cdb63b5` |
| `tflite_pose` | [#23112](https://github.com/esphome/esphome/pull/23112) | `f6282b0afce0` |
| `tflite_tabular` | [#23113](https://github.com/esphome/esphome/pull/23113) | `a565e99826e3` |
| `tflite_audio` | [#24144](https://github.com/esphome/esphome/pull/24144) | `a4e6a05b0c60` |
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

- `tflite_wake_word`: the `micro_wake_word` drop-in of
  [#24144](https://github.com/esphome/esphome/pull/24144), plus what that pull request leaves out:
  `DetectionEvent` callbacks, trained languages, the voice activity state and its
  `USE_TFLITE_WAKE_WORD` defines, and the `output_index` and `inference_interval` options of
  #23387. It shares `task_core`, `ring_buffer_duration` and their validation with `tflite_audio`.
- `tflite_audio` is the head of #24144: it includes #23647, #24142 and #24143 (options, multi-class
  and non-streaming models, `task_core`, `ring_buffer_duration`, `prefer_internal_ram`, the gate).
- `tflite_detection` is the head of #23385, with the YOLOv5 and YOLOv8 outputs.
- `tflite_micro_runtime` and `tflite_model_loader`, `tflite_op_processor` and
  `tflite_model_io` keep their local edits: esp-tflite-micro 1.4.4 with esp-nn 1.6.0 and the
  schema include path.

## Not copied

The configurations do not use these, so they are still only in their pull requests:
the `micro_wake_word` pull requests ([#23387](https://github.com/esphome/esphome/pull/23387),
[#23454](https://github.com/esphome/esphome/pull/23454)) and the
`esp32_camera` window warning ([#22768](https://github.com/esphome/esphome/pull/22768)).

## When a pull request is merged

Remove its folder here and its name from the `components:` lists, so the build uses the
version in ESPHome. The merged version may differ from the copy (option names, defaults), so
check its documentation.
