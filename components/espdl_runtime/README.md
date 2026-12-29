# ESP-DL models

`espdl_image` runs an [ESP-DL](https://github.com/espressif/esp-dl) image model (`.espdl`), as
`tflite_micro_runtime` does for `.tflite` models. The `model:` of `meter_reader_tflite` takes either one.

`espdl_runtime`, `espdl_image` and `image_fill` are copies of ESPHome pull requests (see
[VENDORED.md](../VENDORED.md)).

**Status: alpha.** These copies are compiled for the ESP32 and ESP32-S3 but have not been run on a board.

```yaml
external_components: !include tflite_internal_components.yaml

espdl_image:
  - id: digit_model
    model: "models/digit_recognizer_v43_esp32s3.espdl"   # the file for your chip

meter_reader_tflite:
  model: digit_model
  # ... camera, crop zones, sensors, as with a TFLite model
```

A meter needs `espdl_image`, not a plain `espdl_runtime` entry: only `espdl_image` converts the
camera's pixels to the model's input. The build refuses anything else.

## One file per chip

An `.espdl` file is made for one kind of chip, because the order of its weights depends on it:

| Chip | esp-ppq target | v43 file |
|---|---|---|
| ESP32 | `c` | `digit_recognizer_v43_esp32.espdl` |
| ESP32-S3 | `esp32s3` | `digit_recognizer_v43_esp32s3.espdl` |

A file for the other chip gives the same wrong class for every digit, so the build refuses it.

## Options

| Option | Default | Description |
|---|---|---|
| `model` | required | Local path, git shorthand or http(s) URL of an `.espdl` file, built into the firmware |
| `input_order` | `RGB` | `RGB` or `BGR` |
| `mean`, `std` | 0, 255 | The model's input is (pixel - mean) / std. The default suits a model trained on 0..1 |
| `invert` | `false` | Invert the pixels |
| `output_processing` | `argmax` | `argmax`, `softmax`, `qat_quantized` or `auto_detect`. Use `argmax` for a model ending in softmax |
| `scale_factor` | 1.0 | Divides the class index (0.1 to 100) |
| `param_copy` | `true` | With PSRAM, copy the weights there. `false` leaves them in flash: less RAM, slower |
| `max_internal_size` | 0 | Bytes of internal RAM for tensors when the board has PSRAM |
| `debug` | `false` | Log the ESP-DL memory and per-layer profile after loading |

Leave `frame_width` and `frame_height` out for a meter, and set `input_order`, `mean` and `std`
here rather than `input_order` or `normalize` on `meter_reader_tflite`.

## Limits

- One input and one output. The input is a 1×H×W×C image (1 or 3 channels), int8 or int16.
- One build of `meter_reader_tflite` uses one runtime.
- The model cannot be read from a filesystem or stored compressed.
- The runtime reports no memory figures: the meter's tensor arena and arena efficiency sensors read 0.

## Performance

See [ESP-DL and TFLite Micro performance](PERFORMANCE.md).
