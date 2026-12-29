# ESP-DL and TFLite Micro performance

The v43 digit model run with [ESP-DL](README.md) and with
[`tflite_micro_runtime`](../meter_reader_tflite), on the same ESP32-S3 camera.

**Result:** on this board TFLite Micro is as good or better. Its inference is about 9 ms
faster for 8 digits and it needs far less memory. Both read the meter the same way.

## Test setup

Measured on 2026-12-26 with this repository's first `espdl_runtime`, before it was replaced by the
copy of ESPHome's. The copy has not been measured.

| | |
|---|---|
| Board | AI-On-The-Edge-Cam, ESP32-S3 |
| ESPHome | 2027.1.0-dev |
| Camera window | 432x88 JPEG |
| Digits | 8 zones, each resized to 20x32 RGB |
| `meter_reader_tflite` | `background_inference: true`, `debug: true`, `debug_image_out_serial: true` |
| TFLite model | `digit_recognizer_v43_quantized_integer_quant_uint8.tflite`, `compressed: true` |
| ESP-DL model | `digit_recognizer_v43_esp32s3.espdl`, ESP-DL 3.3.18, default options |

## Time per reading

Averages, with the range in brackets. TFLite: 5 cycles. ESP-DL: 3 cycles.

| Step | TFLite Micro | ESP-DL |
|---|---|---|
| Inference, 8 digits | **170 ms** (169-174) | 179 ms (177-180) |
| Inference, per digit | 21 ms | 22 ms |
| Image preparation (`Preprocessing took`) | 225 ms (189-240), 4 cycles | 214 ms (210-217) |
| `Inference Time` sensor (whole cycle) | 405 ms (364-429) | 400 ms (394-405) |
| `Capture to Publish Time` sensor | 418 ms (375-446) | 411 ms (409-413) |

Only the inference line depends on the runtime. Image preparation is the same code for
both, and it varies more between cycles than the runtimes differ, so the whole cycle is
not measurably faster with either.

Image preparation is inflated in both: `debug_image_out_serial: true` logs pixel values
for every digit while the image is prepared.

## Memory

| | TFLite Micro | ESP-DL | ESP-DL uses |
|---|---|---|---|
| Firmware flash | 1,503,351 B | 2,349,066 B | 826 KB more |
| Static RAM | 163,490 B | 182,278 B | 18 KB more |
| Model working memory | 63,600 B (tensor arena) | 175,952 B (heap) | 110 KB more |
| Model size | 140,752 B | 140,688 B | about the same |

## Readings

Both runtimes read `00239915` in every cycle, the correct value at the time of the test.

| | TFLite Micro | ESP-DL |
|---|---|---|
| Confidence per cycle | 99.2-99.4% | 99.1-99.2% |

This is one unchanged meter value, so it does not compare the accuracy of the two models.

## One `.espdl` file per chip

The ESP32 export (`digit_recognizer_v43_esp32.espdl`) on the ESP32-S3 read every digit
as 8 (`88888888`, confidence about 90%). The build now refuses a file made for the other
kind of chip. See the [README](README.md#one-file-per-chip).

## Not measured

- Plain ESP32 and ESP32-P4.
- ESP-DL with `param_copy: false` or a non-zero `max_internal_size`, which change where
  the model is held in memory.
- Accuracy over many different meter values, and long-running stability.

## Reproduce

Flash the same configuration twice, once with a `tflite_micro_runtime` entry and once
with an `espdl_image` entry under the same `id`, then compare these log lines:

- `Async inference finished in ... ms`
- `Preprocessing took ... ms`
- `'Inference Time' >> ... ms`
- `debug_coordinator` (`Model Size`, `Arena Peak Usage`), with `debug: true` (TFLite only)
- `RAM:` and `Flash:` at the end of the build
