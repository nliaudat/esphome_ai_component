# Components copied from ESPHome pull requests

These components are submitted to [ESPHome](https://github.com/esphome/esphome) and are
still under review. Until they are merged, this repository ships a copy of each one, so a
configuration builds from this repository alone and does not change when a pull request is
updated.

Each folder is the `esphome/components/<name>` folder of the pull request head listed below,
copied on 2026-12-10 and updated on 2026-12-19. The copies build on ESPHome **2026.12.0** (tested on 2026.12.0b2).

| Component | Pull request | Commit |
|---|---|---|
| `tflite_model_source` | [#21282](https://github.com/esphome/esphome/pull/21282) | `b1d442550263` |
| `tflite_op_processor` | [#21283](https://github.com/esphome/esphome/pull/21283) | `1544b0930bfc` |
| `tflite_memory_handler` | [#21284](https://github.com/esphome/esphome/pull/21284) | `91fd7db02ba5` |
| `tflite_output_processor` | [#21285](https://github.com/esphome/esphome/pull/21285) | `eebcf9bbfc86` |
| `tflite_model_loader` | [#21286](https://github.com/esphome/esphome/pull/21286) | `07b7fb305b2a` |
| `tflite_model_debug` | [#21287](https://github.com/esphome/esphome/pull/21287) | `a7e55f648311` |
| `tflite_model_io` | [#23037](https://github.com/esphome/esphome/pull/23037) | `008a7c6e209f` |
| `tflite_micro_runtime` | [#23267](https://github.com/esphome/esphome/pull/23267) | `350df64a0d52` |
| `tflite_invoke_lock` | [#23455](https://github.com/esphome/esphome/pull/23455) | `dc627633a760` |
| `tflite_image` | [#23109](https://github.com/esphome/esphome/pull/23109) | `5502508ba2b0` |
| `tflite_detection` | [#23385](https://github.com/esphome/esphome/pull/23385) | `f7d4049cac49` |
| `tflite_segmentation` | [#23111](https://github.com/esphome/esphome/pull/23111) | `d9c54cdb63b5` |
| `tflite_pose` | [#23112](https://github.com/esphome/esphome/pull/23112) | `4305ab279465` |
| `tflite_tabular` | [#23113](https://github.com/esphome/esphome/pull/23113) | `d49d7cd89026` |
| `tflite_audio_window` | [#24316](https://github.com/esphome/esphome/pull/24316) | `06f584c2534f` |
| `tflite_audio_engine` | [#24317](https://github.com/esphome/esphome/pull/24317) | `e135691691ee` |
| `tflite_audio` | [#24318](https://github.com/esphome/esphome/pull/24318) | `7cd190816d63` |
| `tflite_wake_word` | [#24144](https://github.com/esphome/esphome/pull/24144) | `f71e0f6cf1f5` |
| `tflite_camera` | [#23211](https://github.com/esphome/esphome/pull/23211) | `16c200be073c` |
| `tflite_waveform` | [#23383](https://github.com/esphome/esphome/pull/23383) | `f8f0bb26f1bc` |
| `tflite_ctc` | [#23384](https://github.com/esphome/esphome/pull/23384) | `394ee39a1d54` |
| `tflite_text` | [#23386](https://github.com/esphome/esphome/pull/23386) | `4d43eaa7ebff` |
| `camera`, `camera_encoder`, `camera_image` | [#22766](https://github.com/esphome/esphome/pull/22766) | `c2c7f94917b9` |
| `camera_decoder` | [#22767](https://github.com/esphome/esphome/pull/22767) | `fcff5e735aae` |
| `gauge_needle_detector` | [#22985](https://github.com/esphome/esphome/pull/22985) | `4c690223b391` |
| `analog_gauge_reader` | [#22989](https://github.com/esphome/esphome/pull/22989) | `5e652cf6f70a` |
| `seven_segment_ocr` | [#22999](https://github.com/esphome/esphome/pull/22999) | `5d36116af830` |
| `ssocr_reader` | [#23000](https://github.com/esphome/esphome/pull/23000) | `4c960da3c058` |
| `tflite_forecast` | [#24276](https://github.com/esphome/esphome/pull/24276) | `b60899f4bcce` |

`camera` and `camera_encoder` carry the same changes in #22766 and #22767; the copy is the
#22766 one.

## Local changes

- `gauge_needle_detector/gauge_needle_detector.cpp`: `sine_at()` reads the table directly
  (`memcpy_P` on ESP8266) instead of calling `progmem_load()`. That helper comes from
  [esphome#23899](https://github.com/esphome/esphome/pull/23899), which is not in 2026.12.
- `gauge_needle_detector/hough_transform.cpp`: a magnitude of 255 and more skips the square root.
- `tflite_forecast`: `CONF_HOURS`, `CONF_OUTPUTS`, `CONF_TARGET` and `CONF_VALUE` are defined in
  `__init__.py`, as they are not in 2026.12. `README.md` is added.
- `tflite_audio_engine/__init__.py`: `RING_BUFFER_DURATION_SCHEMA` keeps `cv.All` with `cv.Range`, as
  `cv.time_period_range()` is not in 2026.12. The `use_lut` option is removed, as no schema accepted it; the
  feature table is always compiled in.
- `tflite_image`: the lookup tables share their storage, and the float table is only compiled in
  (`USE_TFLITE_IMAGE_FLOAT32`) when a model has a float32 input.
- `tflite_wake_word/__init__.py`: `CONF_ON_WAKE_WORD_DETECTED` is defined there, as
  `esphome.components.const` does not have it in 2026.12.
- The runtime copies keep their edits for esp-tflite-micro 1.4.4 with esp-nn 1.6.0 (`tflite_micro_runtime`,
  `tflite_model_loader`, `tflite_op_processor`, `tflite_memory_handler`, `tflite_output_processor`,
  `tflite_model_debug`, `tflite_model_io`) and the `micro/` schema include paths. `camera_encoder` uses
  `espressif/esp32-camera` 2.2.0.

## Local only

- `tflite_wake_word` is the head of #24144 (the `micro_wake_word` drop-in, with the voice activity model and the
  `output_index` and `inference_interval` options), plus what that pull request leaves out: `DetectionEvent`
  callbacks, trained languages, `get_model_by_id()`, `get_vad_state()` and `set_vad_enabled()`, the default
  probability cutoff, and the `USE_TFLITE_WAKE_WORD` and `USE_TFLITE_WAKE_WORD_VAD` defines.
- The audio side is three pull requests: `tflite_audio_window` (#24316, the detection window and the model input
  window), `tflite_audio_engine` (#24317, capture and features) and `tflite_audio` (#24318, the detector). They
  replace the single `tflite_audio` folder of #24144.
- `tflite_detection` is the head of #23385, with the YOLOv5 and YOLOv8 outputs; it contains #23110.
- `tflite_text` is the head of #23386, with the WordPiece tokenizer; it contains #23114.

## Not copied

The configurations do not use these, so they are still only in their pull requests:
the `micro_wake_word` pull requests ([#23387](https://github.com/esphome/esphome/pull/23387),
[#23454](https://github.com/esphome/esphome/pull/23454)) and the
`esp32_camera` window warning ([#22768](https://github.com/esphome/esphome/pull/22768)).

## When a pull request is merged

Remove its folder here and its name from the `components:` lists, so the build uses the
version in ESPHome. The merged version may differ from the copy (option names, defaults), so
check its documentation.
