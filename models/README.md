# Digit recognizer models

Models for [`meter_reader_tflite`](../components/meter_reader_tflite). All take a 32×20 RGB digit (uint8) and return 10 classes (0–9). Files are named `digit_recognizer_<version>_quantized_integer_quant_uint8.tflite`; the matching `.txt` lists the layers.

Updated 2026-12-26, from the [digit_recognizer](https://github.com/nliaudat/digit_recognizer) December 2026 exports.

## Recommended

| Chip | Use | Model | Why |
|---|---|---|---|
| ESP32 (e.g. AI-Thinker ESP32-CAM) | Default | **v46** | 0.15 points below v43, with a smaller file, about 20 % less computation and less RAM |
| ESP32 | Fast reads, low power or little RAM | **v40** | Fewest operations and smallest activations, 96.86 % |
| ESP32-S3 | Default | **v43** | Most accurate (98.00 %) |
| ESP32-S3 | Shorter reads | **v46** | 97.85 % |

These picks rest on PC accuracy and computation counts. **None of the current files has been timed or validated on a chip.**

## Benchmark

| Model | Test accuracy % | File KB | Million MACs per digit | Peak activations KB | ESP32 time, estimated |
|---|---|---|---|---|---|
| v43 | 98.00 | 137.5 | 4.42 | 40.0 | ~4 s |
| v46 | 97.85 | 94.9 | 3.50 | 26.3 | ~3 s |
| v16 | 97.55 | 128.0 | 4.78 | 50.0 | ~4 s |
| v24 | 96.92 | 68.9 | 2.75 | 15.6 | ~2.5 s |
| v40 | 96.86 | 50.4 | 1.04 | 7.5 | ~1 s |
| v23 \* | 96.72 | 61.7 | 2.75 | 15.6 | ~2.5 s |
| v3 \* | 95.78 | 37.3 | 1.43 | 12.5 | ~1.5 s |

- **Test accuracy**: the uint8 file on 9,841 held-out images. The images come from the same meters as the training data, so expect less on a new meter. Each model had one training run, so differences of a few tenths may be chance.
- \* v23 and v3 were trained on 2026-12-24 without the off-centre and blurred sets, and tested on that day's split: same size, not exactly the same images.
- **MACs**: multiply-accumulates of the convolution and dense layers. Other operations are not counted.
- **Peak activations**: the most tensor data alive at once, computed from the graph. It is a lower bound for the tensor arena, not the arena size.
- **ESP32 time**: see below.

## Speed

### ESP32

The estimates scale from timings noted in the project's YAML files in June 2026, for earlier exports:

| Model (June export) | Noted time |
|---|---|
| v40 | 990 ms |
| v3 | 1500 ms |
| v23 | 2300 ms |
| v24 | 2600 ms |
| v16 | 4150 ms |

The notes do not record the chip or the number of digits. The configs that hold them build for the AI-Thinker ESP32-CAM. v43 and v46 have never been timed; their estimates come from their MAC counts alone.

### ESP32-S3

There are no per-model timings. The [main README](../README.md) reports, for v3 and 8 digits, under 60 ms on an ESP32-S3 against 1150 ms on an ESP32. The S3 has vector instructions that ESP-NN uses, so all these models should be fast enough for periodic meter reading.

## Notes per model

- **v43, v46**: newest designs, with one weight per position instead of average pooling.
- **v16**: more computation than v43 and lower accuracy. No reason to pick it for a new setup.
- **v24**: normalizes contrast inside the model, using `DIV` and other extra operations (45 in all). v40 scores about the same with under half the MACs.
- **v23, v3**: older training recipe. v3 is the smallest file.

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
