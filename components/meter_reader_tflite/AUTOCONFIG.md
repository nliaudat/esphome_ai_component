# Autoconfig of meter_reader_tflite (Alpha)

> [!WARNING]
> **ALPHA STAGE SOFTWARE**
> It has been tried on one water meter, with an ESP32-S3 (8 MB of PSRAM) and an OV2640.
> Check its result on yours.

The optional `autoconfig:` block of [`meter_reader_tflite`](README.md) sets the reader up by itself, so you
measure no crop zones, no rotation and no camera window. Without the block, none of its code is compiled in
and none of its components are loaded.

- [What it does](#what-it-does)
- [Device or server](#device-or-server)
- [Requirements](#requirements)
- [Search on the device](#search-on-the-device)
- [Search on a server](#search-on-a-server-prototype)
- [Options](#options)
- [Using it](#using-it)
- [When a search fails](#when-a-search-fails)
- [Measured on one board](#measured-on-one-board)
- [Test](#test)

## What it does

**1. A whole frame**, lit by the flash when one is set. The finder model finds the counter in it, and the
up/down model tells whether it is upside down, as
[`meter_window_finder`](../meter_window_finder/README.md) does.

![Whole camera frame of a water meter](images/full_frame.jpg)

**2. The camera's window** is set around the counter, and a new frame of it is taken. The camera now sends
only the counter, at full resolution.

![Camera window around the counter](images/window.jpg)

**3. One crop zone per wheel.** The digit-box model finds each wheel in that frame, turned level. Each zone
is the model's box for that wheel, unchanged. Here in green:

![One zone per wheel](images/window_zones.png)

**4. The reader takes over** with the window, the rotation and the zones. A tilt within 5 degrees of a
quarter turn is taken as that quarter turn: nothing is rotated near 0, and exactly 90, 180 or 270 degrees near
those.

During a search:

- the reader is on hold and takes no reading;
- the `flash_light_controller`'s light is on throughout: it is switched on, given `flash_pre_time` (7 s in
  the sample configs), and switched off when the reader has its zones or when the search fails;
- with the search on the device, the reader is also unloaded, as with "Unload AI Components", to leave the
  memory to the search's models. It is loaded again once it has its zones.

## Device or server

The search runs in one of two places. Reading the meter always runs on the device.

| | On the device | On a server (`server_url`) |
|---|---|---|
| Board | ESP32-S3 with 8 MB of PSRAM | Any with PSRAM; a classic ESP32 is untested |
| Models downloaded by the device | Three, for each search | None |
| Largest free memory block needed | 5.65 MB | About the size of one picture |
| Network | To download the models | To reach the server |
| The picture | Stays on the device | Is sent to the server |
| State | Tried on one meter | Prototype, never run on a device |

A classic ESP32 cannot run the search itself: it reaches only 4 MB of PSRAM.

## Requirements

- An **OV2640** camera with `resolution: 1600x1200` (best) or `800x600`.
- **No `window:` on the `esp32_camera`**: the autoconfig sets it.
- `camera_id` on the reader.
- `psram:` and a network component.
- No `meter_window_finder` in the same configuration: one camera has one window.

For the search on the device, also:

- An ESP32-S3 with 8 MB of PSRAM. Other chips are refused at build time; with less PSRAM the autoconfig
  disables itself at boot and leaves the reader to its configured zones.
- `http_request:` and the three models on `tflite_http_runtime`.
- `tensor_arena_size: 5520KB` on the digit-box model. The build's estimate is larger than the model needs,
  and a block that large may not be free once the reader has run.

## Search on the device

A full configuration is in
[config_prokyber_s3_autoconfig.yaml](../../config_prokyber_s3_autoconfig.yaml). The parts that matter:

```yaml
http_request:

# Downloaded for a search only. Keep a commit in the URL: the firmware holds the checksum of the file.
tflite_http_runtime:
  - id: my_finder_model
    url: https://github.com/nliaudat/esphome_ai_component/blob/62f22dacfe77c5bc32fc4a55834eebb29b39d485/samples/models/meternet_finder_uint8.tflite
  - id: my_updown_model
    url: https://github.com/nliaudat/esphome_ai_component/blob/62f22dacfe77c5bc32fc4a55834eebb29b39d485/samples/models/meternet_updown_uint8.tflite
  - id: my_digitbox_model
    url: https://github.com/nliaudat/esphome_ai_component/blob/62f22dacfe77c5bc32fc4a55834eebb29b39d485/samples/models/meternet_digitbox_uint8.tflite
    tensor_arena_size: 5520KB

# The autoconfig writes one zone per wheel here. No initial_value needed.
globals:
  - id: my_crop_zones
    type: std::string

flash_light_controller:
  id: my_flash_controller
  flash_light: my_flash
  flash_pre_time: 7000ms

meter_reader_tflite:
  camera_id: my_camera
  crop_zones_global: my_crop_zones
  flash_light_controller: my_flash_controller
  # ... model and the rest of the reader
  autoconfig:
    id: my_finder
    finder_model_id: my_finder_model
    updown_model_id: my_updown_model
    digitbox_model_id: my_digitbox_model
    status:
      name: "Counter finder"

button:
  - platform: template
    name: "Autoconfig"
    on_press:
      - lambda: id(my_finder).find();
```

## Search on a server (prototype)

With `server_url`, a [server](../../tools/autoconfig_server/README.md) does the search: the device sends it
one whole frame and applies the answer. Leave out the three model ids, `tflite_http_runtime` and
`http_request`. The models and their code are then not compiled in, and the reader stays loaded.

```yaml
meter_reader_tflite:
  camera_id: my_camera
  flash_light_controller: my_flash_controller
  # ... model and the rest of the reader
  autoconfig:
    id: my_finder
    server_url: http://192.168.1.10:5124
    api_key: !secret autoconfig_api_key
```

A full configuration is in
[config_prokyber_s3_autoconfig_http.yaml](../../config_prokyber_s3_autoconfig_http.yaml).

The server can run on your own network or on Google Cloud Run: see its
[README](../../tools/autoconfig_server/README.md).

A public server runs at `https://autoconfig-server-7kxkkhmjga-ew.a.run.app`, without a key. **It receives
your meter's picture**, serial number and surroundings included, keeps it in memory only for the search, and
promises no availability. Fair use: 10 searches an hour from one address and 200 a day in all.

The server's code is a Python port of the device's. It finds the same counter, but its window can differ from
the device's by a few pixels.

## Options

| Option of `autoconfig:` | Description |
|---|---|
| `id` | For `id(my_finder).find()`. |
| `finder_model_id` | A `tflite_http_runtime` with the finder of [meternet](https://github.com/nliaudat/meternet). |
| `updown_model_id` | The same with the up/down model. |
| `digitbox_model_id` | The same with the digit-box model. |
| `server_url` | A server that does the search. Give it, or the three models. |
| `api_key` | The server's key. Leave it out for a public server. |
| `status` | Text sensor: the window and the number of wheels found, or why the last search failed. |

The block takes the reader's `camera_id` (**required** here) and its `flash_light_controller`, and replaces
its `rotation`.

## Using it

- A search runs **at the first boot**, and when you call `find()`, for example from a button.
- At a restart the **stored result** is used, without a search or a download. It is written to flash as soon
  as the search ends, whatever the `flash_write_interval`.
- The stored window is not checked against the picture: **after moving the camera or the meter, call
  `find()` again.**
- Check the number of wheels in `status` after a search. A wheel that was missed gives a reading with a
  digit missing.
- Give the reader a `crop_zones_global` to see the zones found, and to correct them. A correction lasts until
  the next search or restart.

## When a search fails

With a stored result, the autoconfig goes back to its window and zones, and does not search again by itself.
With nothing stored, the reader stays on hold and the search is repeated:

| Cause | Retry after |
|---|---|
| A model could not be downloaded or run | 1 minute |
| The server was not reached | 1 minute |
| The server refused the picture or gave an unusable answer | 10 minutes |
| The public server's fair-use limit was reached | 1 hour |
| Anything else | 10 minutes |

`status` and the log give the reason:

| Message | What to check |
|---|---|
| `No counter found` | The whole counter is in the picture, in focus and lit. |
| `The counter is not within the frame` | Move the camera so that the counter is clear of the edges. |
| `No digit wheels found` | Light and focus on the wheels; fewer than 3 were seen. |
| `No frame from the camera` | The camera's log. |
| `Unexpected frame size`, `The camera takes no window` | An OV2640 at 1600x1200 or 800x600, with no `window:`. |
| `The finder model did not run`, `The up/down model did not run` | The download, and free PSRAM. |
| `The digit-box model did not run` | A free block of 5.65 MB: see the log line `PSRAM before the digit-box model`. |
| `Needs 8 MB of PSRAM` | This board cannot search itself: use a server. |
| `Server not reached` | `server_url`, and the server. |

## Measured on one board

ESP32-S3 with 8 MB of PSRAM, OV2640 at 1600x1200, one water meter with 8 wheels, search on the device.
These runs used the same search before it became a block of `meter_reader_tflite`.

| | Result |
|---|---|
| Length of a search | About 40 s, 7 s of it waiting for the flash |
| Largest free PSRAM block before the digit-box model | 6.7 to 7.0 MB, of the 5.65 MB needed |
| After 10 minutes of readings | 6.95 MB, the search succeeded |
| Reading with the zones found | All 8 digits right, confidence 0.99 |
| Firmware size | 1.6 MB |

## Test

```bash
python tests/components/meter_reader_tflite/test_digit_boxes.py
```

runs the zone calculation on a PC with the digit-box model, and reads the zones with a digit model. The
server has its own tests, in its [README](../../tools/autoconfig_server/README.md).
