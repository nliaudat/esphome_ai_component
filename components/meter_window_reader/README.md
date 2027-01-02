# Meter Window Reader (Alpha)

> [!WARNING]
> **ALPHA STAGE SOFTWARE**
> This component has run on two ESP32-S3 boards, one of them on a real water meter, but only
> for a short time. Compare its readings with the meter before you rely on them.

`meter_window_reader` reads a mechanical counter from `esp32_camera` frames. The model sees
the whole counter at once, so you set **one crop zone around all the wheels**, not one per
digit, and you never say how many wheels there are.

For each reading it:

1. switches the flash on, when a `flash_light_controller` is set, and takes a fresh frame;
2. turns the frame by `rotation` and cuts the crop zone out, scaled to the model's input;
3. runs the model in a task of its own, so the main loop does not wait for it;
4. publishes the result.

## Which reader

| | `meter_window_reader` | `meter_reader_tflite` |
|---|---|---|
| Crop zones | One for the whole counter | One per digit |
| Rotation | Any angle | Any angle |
| Model | [meternet](https://github.com/nliaudat/meternet) reader, 621 KB | [Digit models](../../models.md), 37 to 138 KB |
| Inference on an ESP32-S3 | 0.9 s | 0.17 s for 8 digits (v43, on another board) |
| Working memory of the model | 1.1 MB, in PSRAM | 64 KB (v43) |
| Status | Alpha | Active |

## Requirements

- An ESP32-S3 with PSRAM. The time and memory above were measured on a Freenove ESP32-S3 N8R8
  (8 MB flash, 8 MB PSRAM). The time on a plain ESP32 has not been measured.
- 8 MB of flash, for updates over the air. On 4 MB, set `compressed: true`: the model then takes
  140 KB less flash, but 620 KB more PSRAM.
- An `esp32_camera` that delivers JPEG frames.
- ESPHome 2026.12.0 or later, and this repository as `external_components`, with no
  `components:` list.

## Configuration

```yaml
globals:
  - id: my_crop_zones
    type: std::string
    initial_value: '"[[120,200,520,260]]"'

meter_window_reader:
  - id: my_model
    reader_id: my_reader
    model: samples/models/meternet_reader_uint8.tflite
    tensor_arena_size: 1400KB
    camera_id: my_camera
    crop_zones_global: my_crop_zones
    rotation: 0
    update_interval: 60s
    value:
      name: "Water meter"
    reading:
      name: "Water meter reading"
    confidence:
      name: "Water meter confidence"
```

A complete example is
[config_sample_meter_window_reader.yaml](../../config_sample_meter_window_reader.yaml).

| Option | Description |
|---|---|
| `model` | **Required.** A model that [`tflite_meter_window`](../tflite_meter_window/README.md) accepts: a local file, `github://` or `http(s)://`. |
| `camera_id` | **Required.** The `esp32_camera`. |
| `crop_zones_global` | **Required.** A `std::string` global with one zone, `[[x1,y1,x2,y2]]`. |
| `rotation` | Clockwise degrees that make the counter level, -360 to 360. Default `0`. |
| `update_interval` | Time between two readings. Default `60s`. |
| `value` | Sensor of the reading as a number. |
| `reading` | Text sensor of the digits, leading zeros included. |
| `confidence` | Sensor of the confidence, in %. |
| `confidence_threshold` | A reading below this is not published as `value`. 0 to 1, default `0.7`. |
| `blank_threshold` | How sure the model must be that a place holds no wheel, to end the reading there. 0.5 to 1, default `0.9`. |
| `validator` | A [`value_validator`](../value_validator/README.md) that checks each value. |
| `flash_light_controller` | A [`flash_light_controller`](../flash_light_controller/README.md) that lights the frame. |
| `data_collector` | A [`data_collector`](../data_collector/README.md) that gets the frame of each reading below `confidence_threshold`. |
| `window_dump` | Adds `request_dump()`, see [Compare the window with the PC](#compare-the-window-with-the-pc). Default `false`. |
| `tensor_arena_size`, `compressed`, `debug` | As for the other TFLite components. |

`id` is the model and `reader_id` the reader itself.

## Set the crop zone

[`meter_window_finder`](../meter_window_finder/README.md) can do this for you:
follow the [guide](../../wiki/Whole%20Counter%20Reader.md). By hand:

The zone is measured in pixels of the **rotated** frame, at the camera's `resolution`.

1. Save a picture from the camera, in Home Assistant for example, at its full size.
2. Find the rotation that makes the counter level, with the digits upright.
3. Draw one box around the whole counter: from the left edge of the first wheel to the right
   edge of the last one, and as high as the opening the wheels show through. Leave no margin:
   the model was trained on tight boxes.

For a rotation of 0, 90, 180 or 270 degrees, [digits.html](../../draw_regions/digits.html)
does this in the browser: set the rotation, draw the box as if it were a single digit, and
copy the `initial_value` it gives.

**Do not use that tool for any other angle**: its zones are then wrong. Turn the picture first,
then read the corners of the box in an image editor:

```bash
python -c "from PIL import Image; Image.open('frame.jpg').rotate(-1.5, expand=True).save('level.png')"
```

This is for `rotation: 1.5`: Pillow counts the other way round, hence the minus sign. The
corners you read are right to within a pixel or so.

If you set a `window` on the camera, the zone is measured in the frame the camera then delivers.

### Change the zone without a new build

The reader looks at the global before each reading. This action sets it from Home Assistant:

```yaml
api:
  actions:
    - action: set_crop_zone
      variables:
        zone: string
      then:
        - globals.set:
            id: my_crop_zones
            value: !lambda return zone;
```

Add `restore_value: true` to the global to keep the change after a restart. An empty string
does not clear the zone: the last one stays in use.

## What is published

| Reading | `reading` and `confidence` | `value` |
|---|---|---|
| Confidence at or above the threshold | Published | Published, if the validator accepts it |
| Confidence below the threshold | Published | Keeps its last state |
| No digit found | Published, `reading` empty | Keeps its last state |
| No frame, or a zone outside the frame | Keep their last state | Keeps its last state |

- The confidence is that of the least certain digit, or of the empty place after the last one
  if that is lower.
- The threshold applies before the validator, which accepts any value within its limits,
  whatever its confidence.
- `value` is the digits as a whole number. If the last wheels are decimals, divide it with a
  sensor filter, `multiply: 0.001` for three decimals.
- A float is exact only up to 16,777,216, so `value` can be slightly off from 8 digits on.
  `reading` is always exact.
- With a `validator`, a reading of more than 9 digits is not published as `value`.

## Accuracy

Whole counters read exactly right, by this model on a PC:

| Test set | Right |
|---|---|
| Two meters of the author, also seen in training (5,823 photos) | 81.3 % |
| Dryad, 5 digits (2,000 photos) | 97.7 % |
| Dryad, 6 digits (400 photos) | 84.8 % |

There is no figure for unfamiliar meters. The threshold of 0.7 was chosen with the
unquantized version of the model, so adjust it to what you see.

The model was trained partly on public photo sets whose terms may restrict its use, above all
a commercial one. See [Data](https://github.com/nliaudat/meternet/blob/main/docs/data.md) in
meternet.

## Troubleshooting

| Log message | What to do |
|---|---|
| `The crop zones need one zone around the whole counter` | The global is empty, badly written, or has several zones. |
| `The crop zone [...] is not within the ... frame` | The message gives the size of the rotated frame. Measure the zone in it. |
| `No frame from the camera` | No frame came within 15 seconds. Check the camera. |
| `The previous reading is not finished` | `update_interval` is shorter than a reading, flash included. |
| `The model is not loaded` | See the log of the boot. Usually `tensor_arena_size` is too small or there is no PSRAM. |

If the confidence is low, first check that the zone is tight and level and holds every wheel.

## Compare the window with the PC

This shows whether the board cuts the counter out as the training of the model did. Set
`window_dump: true` on the reader and add an action that asks for a dump:

```yaml
api:
  actions:
    - action: dump_window
      then:
        - lambda: id(my_reader).request_dump();
```

After the action, the next reading writes its camera frame and its window to the log, in a few
hundred lines. The camera cannot reuse that frame until the dump ends. Save the log, then:

```bash
python tools/compare_meter_window.py board.log --save windows.png
```

It cuts the logged frame on the PC, gives the difference in grey levels, and reads both windows if
`ai-edge-litert` is installed. It needs numpy and Pillow.

## Test

```bash
python tests/components/meter_window_reader/test_window_cut.py
```

It needs `g++`, numpy and Pillow. It checks quarter turns, colour order and zone limits, and
compares windows with those Pillow makes, as in the training of the model.
