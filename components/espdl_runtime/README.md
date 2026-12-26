# espdl_runtime

Loads an [ESP-DL](https://github.com/espressif/esp-dl) model (`.espdl`) and runs it, as
`tflite_micro_runtime` does for `.tflite` models. The `model:` of `meter_reader_tflite` takes either one.

**Status: alpha.** Checked on an ESP32-S3 with the v43 model (8 digits in about 180 ms). It compiles for ESP32, where readings have not been checked on a board.

```yaml
external_components:
  - source: github://nliaudat/esphome_ai_component
    components: [espdl_runtime, meter_reader_tflite, esp32_camera_utils,
                 tflite_model_source, tflite_output_processor]

espdl_runtime:
  - id: digit_model
    model: "models/digit_recognizer_v43_esp32s3.espdl"   # the file for your chip

meter_reader_tflite:
  model: digit_model
  # ... camera, crop zones, sensors, as with a TFLite model
```

## Performance

See [ESP-DL and TFLite Micro performance](PERFORMANCE.md): measurements of the v43 model on an ESP32-S3.

## One file per chip

An `.espdl` file is made for one kind of chip, because the order of its weights depends on it:

| Chip | esp-ppq target | v43 file |
|---|---|---|
| ESP32 | `c` | `digit_recognizer_v43_esp32.espdl` |
| ESP32-S3 | `esp32s3` | `digit_recognizer_v43_esp32s3.espdl` |

A file for the other chip gives the same wrong class for every digit (an ESP32 file on an S3
reads all 8s), so the build refuses it.

## Options

| Option | Default | Description |
|---|---|---|
| `model` | required | Local path, git shorthand or http(s) URL of an `.espdl` file, built into the firmware |
| `input_scale` | 1/255 | Value of one pixel step. The default suits a model trained on 0..1 |
| `output_processing` | `argmax` | `argmax`, `softmax`, `qat_quantized` or `auto_detect`. Use `argmax` for a model ending in softmax |
| `scale_factor` | 1.0 | Divides the class index |
| `param_copy` | `true` | With PSRAM, copy the weights there. `false` leaves them in flash: less RAM, slower |
| `max_internal_size` | 0 | Bytes of internal RAM for tensors when the board has PSRAM |
| `debug` | `false` | Log the ESP-DL memory and per-layer profile after loading |

## Limits

- One input and one output. The input is a 1×H×W×C image (1 or 3 channels), int8 or int16.
- One build of `meter_reader_tflite` uses one runtime.
- The model cannot be read from a filesystem or stored compressed.
- There is no tensor arena: the arena sensors report the heap taken by loading the model.
