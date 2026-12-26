# Digit recognizer models

Models for [`meter_reader_tflite`](../components/meter_reader_tflite), in `.tflite` form (below) and, for v43, `.espdl` form ([ESP-DL](#esp-dl)). All take a 32×20 RGB digit (uint8) and return 10 classes (0–9). Files are named `digit_recognizer_<version>_quantized_integer_quant_uint8.tflite`; the matching `.txt` lists the layers.

Updated 2026-12-26, from the [digit_recognizer](https://github.com/nliaudat/digit_recognizer) December 2026 exports.

## Recommended

| Chip | Use | Model | Why |
|---|---|---|---|
| ESP32 (e.g. AI-Thinker ESP32-CAM) | Default | **v46** | 0.15 points below v43, with a smaller file, less RAM and about 20 % faster (3.1 s against 3.8 s) |
| ESP32 | Fast reads, low power or little RAM | **v40** | Fastest measured (0.89 s), smallest activations, 96.86 % |
| ESP32-S3 | Default | **v43** | Most accurate (98.00 %), 0.42 s |
| ESP32-S3 | Shorter reads | **v46** | 97.85 %, less computation than v43; not timed on this chip |

These picks rest on PC accuracy, computation counts and the timings below. **Accuracy has not been validated on a chip.**

## Benchmark

| Model | Test accuracy % | File KB | Million MACs per digit | Peak activations KB | ESP32 ms | ESP32-S3 ms |
|---|---|---|---|---|---|---|
| v43 | 98.00 | 137.5 | 4.42 | 40.0 | **3820** | **420** |
| v46 | 97.85 | 94.9 | 3.50 | 26.3 | **3100** | — |
| v16 | 97.55 | 128.0 | 4.78 | 50.0 | ~4000 | — |
| v24 | 96.92 | 68.9 | 2.75 | 15.6 | **2200** | **270** |
| v40 | 96.86 | 50.4 | 1.04 | 7.5 | **890** | — |
| v23 \* | 96.72 | 61.7 | 2.75 | 15.6 | ~2500 | — |
| v3 \* | 95.78 | 37.3 | 1.43 | 12.5 | ~1500 | — |

- **Test accuracy**: the uint8 file on 9,841 held-out images. The images come from the same meters as the training data, so expect less on a new meter. Each model had one training run, so differences of a few tenths may be chance.
- \* v23 and v3 were trained on 2026-12-24 without the off-centre and blurred sets, and tested on that day's split: same size, not exactly the same images.
- **MACs**: multiply-accumulates of the convolution and dense layers. Other operations are not counted.
- **Peak activations**: the most tensor data alive at once, computed from the graph. It is a lower bound for the tensor arena, not the arena size.
- **ESP32 / ESP32-S3 ms**: inference time. **Bold** is measured on a board, ~ is estimated, — is not measured. See below.

## Speed

Measured inference times, from `benchmark/hardware_timings.csv` in [digit_recognizer](https://github.com/nliaudat/digit_recognizer) (2026-12-26):

| Model | ESP32 ms | ESP32-S3 ms |
|---|---|---|
| v40 | 890 | — |
| v24 | 2200 | 270 |
| v46 | 3100 | — |
| v43 | 3820 | 420 |

The file does not record the number of digits per reading or the board model, so use these to compare models. Your time will depend on your setup.

v16, v23 and v3 have not been measured. Their ESP32 estimates scale from timings noted in the project's YAML files in June 2026, for earlier exports.

On the two models timed on both chips, the ESP32-S3 is 8 to 9 times faster than the ESP32: it has vector instructions that ESP-NN uses.

## Notes per model

- **v43, v46**: newest designs, with one weight per position instead of average pooling.
- **v16**: more computation than v43 and lower accuracy. No reason to pick it for a new setup.
- **v24**: normalizes contrast inside the model, using `DIV` and other extra operations (45 in all). v40 scores about the same with under half the MACs.
- **v23, v3**: older training recipe. v3 is the smallest file.

## ESP-DL

`digit_recognizer_v43_esp32.espdl` (ESP32) and `digit_recognizer_v43_esp32s3.espdl` (ESP32-S3) are the v43 model for [ESP-DL](../components/espdl_runtime) (int8 input, float output). Use the file for your chip. Use it with `espdl_runtime` and `meter_reader_tflite: model:`. The tables above are for the `.tflite` files. On one ESP32-S3 camera, the ESP-DL S3 file took 179 ms for 8 digits and the `.tflite` file 170 ms ([comparison](../components/espdl_runtime/PERFORMANCE.md)); its accuracy on a test set has not been compared.

## Usage

```yaml
tflite_micro_runtime:
  - id: digit_model
    model: "models/digit_recognizer_v46_quantized_integer_quant_uint8.tflite"
    # tensor_arena_size is estimated from the model; set it only if loading fails

meter_reader_tflite:
  model: digit_model
  # ... camera, crop zones, sensors
```

After changing model, read the inference time and arena use from the device (`debug: true` on the model entry, or the `total_inference_time_sensor` option) and check readings against the meter for a few days.
