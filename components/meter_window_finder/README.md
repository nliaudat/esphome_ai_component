# Meter Window Finder (Alpha)

> [!WARNING]
> **ALPHA STAGE SOFTWARE**
> This component has found one real counter, on an AI-On-The-Edge-Cam ESP32-S3, and the
> counters of two stored photos on a Freenove ESP32-S3 N8R8. Check its result on your meter.

`meter_window_finder` sets up a [`meter_window_reader`](../meter_window_reader/README.md) by
itself: it finds the counter in the whole camera frame, so you measure no crop zone, no
rotation and no camera window.

A search:

1. puts the reader on hold and takes a whole frame, lit by the flash when one is set;
2. downloads the finder model and looks three times: at the whole frame, then at two close-ups;
3. downloads a second model that tells whether the counter is upside down;
4. sets the camera's window around the counter, and the reader's crop zone and rotation;
5. waits for a frame of the new size, stores the result and lets the reader go.

It searches at the first boot, and when you call `find()`, after you moved the camera for
example. At a restart it uses the stored result, without a search or a download.

The [guide](../../wiki/Whole%20Counter%20Reader.md) explains the whole setup step by step, with
[config_sample_meter_window_finder.yaml](../../config_sample_meter_window_finder.yaml).

## Requirements

- An ESP32-S3 with 8 MB of PSRAM. A search needs an estimated 4.6 MB, next to the 1.1 MB of the reader.
  All of it is freed afterwards.
- An **OV2640** camera with `resolution: 1600x1200` (best) or `800x600`. At those sizes the
  window is exact to the pixel. The OV3660 and OV5640 enlarge a window to the whole
  resolution or refuse it, so they do not work.
- **No `window:` on the `esp32_camera`**: the finder sets it.
- `http_request:`, and a network connection during a search.

## Configuration

```yaml
http_request:

tflite_http_runtime:
  - id: my_finder_model
    url: https://github.com/nliaudat/esphome_ai_component/blob/62f22dacfe77c5bc32fc4a55834eebb29b39d485/samples/models/meternet_finder_uint8.tflite
  - id: my_updown_model
    url: https://github.com/nliaudat/esphome_ai_component/blob/62f22dacfe77c5bc32fc4a55834eebb29b39d485/samples/models/meternet_updown_uint8.tflite

globals:
  - id: my_crop_zones # the reader's crop_zones_global; no initial_value needed
    type: std::string

meter_window_finder:
  id: my_finder
  camera_id: my_camera
  reader_id: my_reader
  finder_model_id: my_finder_model
  updown_model_id: my_updown_model
  status:
    name: "Counter finder"

button:
  - platform: template
    name: "Find counter"
    on_press:
      - lambda: id(my_finder).find();
```

| Option | Description |
|---|---|
| `camera_id` | The `esp32_camera`; the reader has to use the same one. |
| `reader_id` | The `reader_id` of the `meter_window_reader`. Its `rotation` is replaced. |
| `finder_model_id` | **Required.** A `tflite_http_runtime` with the finder of [meternet](https://github.com/nliaudat/meternet). |
| `updown_model_id` | **Required.** A `tflite_http_runtime` with the up/down model of meternet. |
| `flash_light_controller` | A [`flash_light_controller`](../flash_light_controller/README.md) that lights the frame. |
| `status` | Text sensor: the window found, or why the last search failed. |

Keep a commit in the URLs, as above, not a branch: the firmware holds the checksum of the
models, so a file that changes later is refused.

The window follows the rules of the OV2640: offsets in steps of 4 pixels, a width in steps of 16
and a height in steps of 8, all within the frame. The reader starts only after a frame of exactly
that size has arrived.

The zone found is written to the reader's `crop_zones_global`. You can correct it there; the
change lasts until the next search or restart.

## When a search fails

The finder goes back to the stored window. With nothing stored, the reader stays on hold and
the search is repeated after 10 minutes, or after 1 minute when a model could not be downloaded
or run.

| Status | What to do |
|---|---|
| `No counter found` | Check the picture: light, focus, and the whole counter in view. |
| `The finder model did not run`, `The up/down model did not run` | See the log: the download failed, or there is not enough PSRAM. |
| `The counter is not within the frame` | More than a tenth of it is outside the picture. Move the camera. |
| `The camera takes no window`, `Unexpected frame size` | The camera is not an OV2640, or refused the window. |
| `No frame from the camera` | No frame came within 15 seconds. |

The finder can also be wrong without noticing. Check the camera picture after a search: it
should show the counter and little else.

## Time and memory

Measured on a Freenove ESP32-S3 N8R8, with a frame of 1600x1200:

| Step | Time |
|---|---|
| Decode the frame, at half its size | 0.8 s |
| Finder model, for each of the three looks | 1.2 s |
| Up/down model, for each of its two runs | 0.12 s |
| Whole search, with a good network and without the flash | about 13 s |

The first of these, and the preparation of each model input, run on the main loop. The longest
pause was 1.6 s; the board does nothing else then. The finder model works in 2.4 MB of PSRAM,
the up/down model in 0.5 MB.

## Test

```bash
python tests/components/meter_window_finder/test_counter_finder.py
```

compares the calculations, on a PC, with numpy and Pillow versions of those in meternet.
