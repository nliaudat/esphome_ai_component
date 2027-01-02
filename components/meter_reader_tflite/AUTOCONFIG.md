# Autoconfig of meter_reader_tflite (Alpha)

> [!WARNING]
> **ALPHA STAGE SOFTWARE**
> It has been tried on one water meter, with an ESP32-S3 (8 MB of PSRAM) and an OV2640.
> Check its result on yours.

The optional `autoconfig:` block of [`meter_reader_tflite`](README.md) sets the reader up by itself, so you
measure no crop zones, no rotation and no camera window. Without the block, none of its code is compiled in
and none of its components are loaded.

A search:

1. puts the reader on hold and takes a whole frame, lit by the flash when one is set;
2. finds the counter and tells whether it is upside down, as
   [`meter_window_finder`](../meter_window_finder/README.md) does;
3. sets the camera's window around the counter and takes a new frame of it;
4. finds each wheel in that frame, turned level;
5. sets the reader's rotation and one crop zone per wheel, stores them and lets the reader go.
   Each zone is the digit-box model's box for that wheel, unchanged.
   A tilt under 5 degrees either way is ignored: nothing is rotated.

The `flash_light_controller`'s light is on for the whole search: it is switched on, given `flash_pre_time`
(7 s in the sample config) and switched off when the reader has its zones, or when the search fails.

During a search the reader is unloaded, as with "Unload AI Components", to leave the memory to the
search's models. It is loaded again once it has its zones. After a failed search with nothing stored it
stays unloaded until a search succeeds.

It searches at the first boot, and when you call `find()`. At a restart it uses the stored
result, without a search or a download. The result is written to flash as soon as the search ends,
whatever the `flash_write_interval`. The stored window is not checked against the picture: after
moving the camera or the meter, call `find()` again.

## Search on a server (prototype)

With `server_url`, a [server](../../tools/autoconfig_server/README.md) does the search: the device sends it one
whole frame and applies the answer. Leave out the three model ids, `tflite_http_runtime` and `http_request`.
The models and their code are then not compiled in, the reader stays loaded, and no ESP32-S3 is required
(a classic ESP32 is untested).

```yaml
meter_reader_tflite:
  camera_id: my_camera
  flash_light_controller: my_flash_controller
  # ... model and the rest of the reader
  autoconfig:
    server_url: http://192.168.1.10:5124
    api_key: !secret autoconfig_api_key
```

A public server runs at `https://autoconfig-server-7kxkkhmjga-ew.a.run.app`, without a key. **It receives
your meter's picture**, serial number and surroundings included, keeps it in memory only for the search, and
promises no availability. Fair use: 10 searches an hour from one address and 200 a day in all.

See [config_prokyber_s3_autoconfig_http.yaml](../../config_prokyber_s3_autoconfig_http.yaml).

## Requirements

- An ESP32-S3 with 8 MB of PSRAM. The digit-box model needs about 5.5 MB of it during a search.
  Other chips are refused at build time; with less PSRAM the component disables itself at boot and
  leaves the reader to its configured zones.
- `tensor_arena_size: 5520KB` on the digit-box model. The build's estimate is larger than the model needs,
  and a block that large may not be free once the reader has run.
- An **OV2640** camera with `resolution: 1600x1200` (best) or `800x600`.
- **No `window:` on the `esp32_camera`**: the finder sets it.
- `http_request:`, and a network connection during a search.
- No `meter_window_finder` in the same configuration: one camera has one window.

## Configuration

See [config_prokyber_s3_autoconfig.yaml](../../config_prokyber_s3_autoconfig.yaml).

```yaml
http_request:

tflite_http_runtime:
  - id: my_finder_model
    url: https://github.com/nliaudat/esphome_ai_component/blob/62f22dacfe77c5bc32fc4a55834eebb29b39d485/samples/models/meternet_finder_uint8.tflite
  - id: my_updown_model
    url: https://github.com/nliaudat/esphome_ai_component/blob/62f22dacfe77c5bc32fc4a55834eebb29b39d485/samples/models/meternet_updown_uint8.tflite
  - id: my_digitbox_model
    url: https://github.com/nliaudat/esphome_ai_component/blob/62f22dacfe77c5bc32fc4a55834eebb29b39d485/samples/models/meternet_digitbox_uint8.tflite

meter_reader_tflite:
  camera_id: my_camera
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

The block takes the reader's `camera_id` (**required** here), its `flash_light_controller`, which lights the
frames, and replaces its `rotation`.

| Option of `autoconfig:` | Description |
|---|---|
| `id` | For `id(my_finder).find()`. |
| `finder_model_id` | A `tflite_http_runtime` with the finder of [meternet](https://github.com/nliaudat/meternet). |
| `updown_model_id` | The same with the up/down model. |
| `digitbox_model_id` | The same with the digit-box model. The three model ids, or `server_url`. |
| `server_url`, `api_key` | A server that does the search instead. Leave `api_key` out for a public server. |
| `status` | Text sensor: the window and the number of wheels found, or why the last search failed. |

Give the reader a `crop_zones_global` to see the zones found, and to correct them. A correction
lasts until the next search or restart.

Check the number of wheels in `status` after a search. A wheel that was missed gives a reading
with a digit missing.

## When a search fails

The finder goes back to the stored window and zones. With nothing stored, the reader stays on
hold and the search is repeated after 10 minutes, or after 1 minute when a model could not be
downloaded or run. The messages are those of
[`meter_window_finder`](../meter_window_finder/README.md#when-a-search-fails), and
`No digit wheels found` or `The digit-box model did not run`.

## Test

```bash
python tests/components/meter_reader_tflite/test_digit_boxes.py
```

runs the zone calculation on a PC with the digit-box model, and reads the zones with a digit model.
