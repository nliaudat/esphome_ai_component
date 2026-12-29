# tflite_meter_window

Runs a model that reads a whole mechanical counter at once, and turns its output into digits
and a confidence. It is made for the reader of
[meternet](https://github.com/nliaudat/meternet).

To read a meter with a camera, use
[`meter_window_reader`](../meter_window_reader/README.md), which loads this component itself.
Use `tflite_meter_window` directly when you supply the picture of the counter yourself.

## Configuration

```yaml
tflite_meter_window:
  - id: my_model
    decoder_id: my_decoder
    model: samples/models/meternet_reader_uint8.tflite
    tensor_arena_size: 1400KB
```

| Option | Description |
|---|---|
| `model` | **Required.** The model: a local file, `github://` or `http(s)://`. |
| `decoder_id` | Gives access to the reading in a lambda. |
| `confidence_threshold` | Below this, `is_sure()` is false. 0 to 1, default `0.7`. |
| `blank_threshold` | How sure the model must be that a slot holds no wheel, to end the reading there. 0.5 to 1, default `0.9`. |
| `tensor_arena_size`, `compressed`, `debug` | As for the other TFLite components. |

The input options of `tflite_image` are accepted too. The meternet model needs none of them.

## Use it in a lambda

`window` is the counter alone, level, 320 x 48 pixels in RGB, row by row:

```cpp
if (id(my_model)->run(window, 320 * 48 * 3)) {
  const auto &reading = id(my_decoder)->reading();
  ESP_LOGI("meter", "%s, confidence %.2f%s", reading.digits, reading.confidence,
           id(my_decoder)->is_sure() ? "" : ", to check");
}
```

`run()` blocks for 0.9 s on an ESP32-S3, so set the task watchdog accordingly.
[config_sample_meter_window.yaml](../../config_sample_meter_window.yaml) runs stored windows
this way and compares the digits with the PC's.

## Models it accepts

One output, `[1, slots, 11]`, of type float32, int8 or uint8, with at most 16 slots. The 11
values of a slot are the probabilities of the digits 0 to 9, then of "no wheel". A quantized
model without its softmax is refused while validating; a float32 one cannot be checked.

## How a reading is made

- Slots are read from left to right, up to the first one whose "no wheel" reaches
  `blank_threshold`.
- Before that, a slot takes its likeliest digit, even where "no wheel" is likelier. A faint
  last wheel, or one between two digits, would otherwise be dropped.
- The confidence is the lowest probability among the digits read and of the "no wheel" that
  ended the reading.

## Measured

On a Freenove ESP32-S3 N8R8, with the meternet reader:

| | |
|---|---|
| Time per reading | 0.88 s at most |
| Tensor arena used | 1,102,572 bytes, in PSRAM |
| Same digits as on the PC | 8 of 8 stored windows |

## Test

```bash
python tests/components/tflite_meter_window/test_meter_window.py
```
