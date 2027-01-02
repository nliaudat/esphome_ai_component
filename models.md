# Digit recognition models

The models that read meter digits with [`meter_reader_tflite`](components/meter_reader_tflite/README.md): which one to pick, how fast each is on a board, and how to use it. The files are in [`models/`](models/README.md).

Every model takes one digit as a 20×32 (width × height) RGB image and returns 10 classes (0–9).

## Which model

| Chip | Need | Model |
|---|---|---|
| ESP32 | General use | **v46** |
| ESP32 | Shortest inference | **v40** |
| ESP32-S3 | Highest accuracy | **v43** |

To read the whole counter with one crop zone instead of one per digit, on an ESP32-S3 with PSRAM, see [`meter_window_reader`](components/meter_window_reader/README.md) (alpha). It uses another model, which is not in the table below.

## Accuracy, size and speed

| Model | Test accuracy % | File KB | ESP32 ms | ESP32-S3 ms |
|---|---|---|---|---|
| v43 | 98.00 | 137.5 | 3820 | 420 |
| v46 | 97.85 | 94.9 | 3100 | — |
| v16 | 97.55 | 128.0 | — | — |
| v24 | 96.92 | 68.9 | 2200 | 270 |
| v40 | 96.86 | 50.4 | 890 | — |
| v23 | 96.72 | 61.7 | — | — |
| v3 | 95.78 | 37.3 | — | — |

"—" means not measured.

- **Accuracy** is for the `.tflite` file on held-out images from the same meters as the training data, as listed in [`models/README.md`](models/README.md). Expect less on a new meter. It has not been measured on a chip. v23 and v3 were trained and tested on an earlier split, so compare them with the others only roughly.
- **Speed** is the inference time measured on real boards. The board model and the number of digits were not recorded, so use these times to compare models, not to predict your own.

## TFLite Micro or ESP-DL

v43 is also available for [ESP-DL](components/espdl_runtime/README.md) (alpha). Measured on one ESP32-S3 camera with 8 digits:

| | TFLite Micro | ESP-DL 3.3.18 |
|---|---|---|
| Inference, 8 digits | 170 ms | 179 ms |
| Whole cycle | 405 ms | 400 ms |
| Model working memory | 63,600 B | 175,952 B |
| Firmware flash | 1,503,351 B | 2,349,066 B |

Use TFLite Micro unless you have a reason not to: it is as fast and needs far less memory. Setup and limits are in the [performance page](components/espdl_runtime/PERFORMANCE.md).

These times come from a separate measurement from the table above. Do not compare the two.

An `.espdl` file works only on the chip it was made for:

| Chip | File |
|---|---|
| ESP32 | `models/digit_recognizer_v43_esp32.espdl` |
| ESP32-S3 | `models/digit_recognizer_v43_esp32s3.espdl` |

The ESP32 file has not been checked on a board.

## Use a model

```yaml
tflite_micro_runtime:
  - id: digit_model
    model: "models/digit_recognizer_v46_quantized_integer_quant_uint8.tflite"
    compressed: true  # smaller in flash, inflated into RAM while loaded
    debug: true       # logs memory use; remove once it works

meter_reader_tflite:
  model: digit_model
  # camera, crop zones and sensors: see the component's README
```

The other files are named the same way: `digit_recognizer_<version>_quantized_integer_quant_uint8.tflite`.

After changing the model, check the readings against the meter for a few days.

## Where the models come from

They are trained and benchmarked in [digit_recognizer](https://github.com/nliaudat/digit_recognizer). Board times are kept there in `benchmark/hardware_timings.csv`.
