# Whole-counter reader with automatic setup

This guide takes you from an ESP32-S3 camera board to a water, gas or electricity counter in
Home Assistant. You measure nothing in the picture: the board finds the counter by itself and
reads all its wheels at once.

> **Alpha.** This setup has run on one real water meter so far, for a short time. Compare its
> readings with the meter before you rely on them.

- [How it works](#how-it-works)
- [What you need](#what-you-need)
- [Install](#install)
- [First start](#first-start)
- [Everyday use](#everyday-use)
- [When something goes wrong](#when-something-goes-wrong)
- [Measured figures](#measured-figures)
- [Limits](#limits)
- [For developers](#for-developers)

## How it works

There are two parts. The **finder** runs once, when the board is new or the camera has moved. The
**reader** runs every minute.

```mermaid
flowchart TD
    subgraph search [Search: first start, or button]
        A[Whole picture, 1600x1200] --> B[Finder model: where is the counter?]
        B --> C[Up/down model: is it upside down?]
        C --> D[Set camera window, crop zone and rotation]
    end
    subgraph reading [Reading: every 60 seconds]
        E[Small picture of the counter] --> F[Turn it level and cut the counter out]
        F --> G[Reader model: all digits at once]
        G --> H[Confidence and plausibility checks]
        H --> I[Home Assistant]
    end
    D --> E
```

After a search, the camera delivers only the part of the picture that holds the counter. The two
search models are downloaded for the search and removed from memory afterwards. The reader model is
part of the firmware, so **readings need no internet connection**, and all models run on the board.

| Component | Job |
|---|---|
| [`meter_window_finder`](../components/meter_window_finder/README.md) | Finds the counter and sets up the reader. |
| [`meter_window_reader`](../components/meter_window_reader/README.md) | Takes a picture, cuts the counter out and publishes the reading. |
| [`tflite_meter_window`](../components/tflite_meter_window/README.md) | Turns the output of the reader model into digits and a confidence. |
| `tflite_http_runtime` | Downloads and runs the two search models ([ESPHome #24957](https://github.com/esphome/esphome/pull/24957)). |
| [`value_validator`](../components/value_validator/README.md) | Refuses values that cannot be right, such as a big jump. |
| [`flash_light_controller`](../components/flash_light_controller/README.md) | Lights the counter for each picture. |

The three models come from [meternet](https://github.com/nliaudat/meternet).

## What you need

- **A board with an ESP32-S3, 8 MB of PSRAM and an OV2640 camera.** The finder does not work with an
  OV3660 or OV5640. The setup was tested on the
  [AI-On-The-Edge-Cam](boards.md) with 16 MB of flash.
- **A fixed mount.** The whole counter must be in the picture, sharp, and without reflections from
  the flash. It may be tilted or upside down.
- **Wi-Fi at the meter**, with internet access during a search.
- **ESPHome 2026.12.0 or later**, and a copy of this repository.

## Install

1. **Fill in `secrets.yaml`**, in the folder of the configuration:

   ```yaml
   wifi_ssid_1: "my network"
   wifi_password_1: "..."
   wifi_ssid_2: "my second network"
   wifi_password_2: "..."
   fallback_hotspot_password: "..."
   ```

   With one network only, remove the second one from `wifi.yaml`.

2. **Adapt [config_sample_meter_window_finder.yaml](../config_sample_meter_window_finder.yaml)**:

   | Setting | Change it when |
   |---|---|
   | `name`, `friendly_name`, `id_prefix` | Always: give your board its own name. |
   | `boards/...` under `packages` | You have another board. It must have a flash light with the id `${id_prefix}_flash`; without one, remove `flash_light_controller` everywhere. |
   | `unit_of_measurement`, `device_class` | Your meter is not a water meter whose last wheel counts litres. |
   | `filters` under `value` | The last wheels are decimals: `multiply: 0.001` for three of them. |
   | `max_absolute_diff` | The last wheel can move by more than 300 between two readings. |

   Leave `camera_resolution` at `1600x1200`, and do not add a `window:` to the camera.

3. **Build it and flash it**, over USB the first time:

   ```bash
   esphome run config_sample_meter_window_finder.yaml
   ```

   The first build takes a while, 12 to 15 minutes on the PC used for the tests.

4. **Add the board in Home Assistant**, which discovers it by itself.

## First start

The board searches for the counter as soon as it runs. Watch these entities:

| Entity | What you see |
|---|---|
| Counter Finder | `Searching`, then a text such as `Window 912,460 480x136, rotation 0.6` |
| The camera | The whole picture first, then only the counter |
| Meter Reading Digits | Every reading, leading zeros included, even an uncertain one |
| Meter Reading Confidence | How sure the model is of its least certain digit, in % |
| Meter Reading | The value, once it passed all checks |

The text of the finder means: the camera window starts at 912,460 in the whole picture, is
480x136 pixels in size, and is turned by 0.6 degrees to be level.

**Check two things:**

1. The camera picture shows the whole counter, from the first wheel to the last, and little else.
2. "Meter Reading Digits" is what you read on the meter.

**"Meter Reading" stays empty at first.** Below 90 % confidence, the validator wants the same first
value three times in a row, so about three minutes, or longer while the last wheel turns. To skip
that, run the action `set_last_valid_value` of the board in Home Assistant, with the value on the
meter as a whole number, without a decimal point.

## Everyday use

- **You moved the camera or the meter:** press **Find Counter**. Without that, the board keeps
  reading the old place.
- **The board restarts:** nothing to do. It uses the stored result, without a new search.
- **A new picture setting** (brightness, exposure and so on): change it in Home Assistant, and look
  at the confidence of the next readings.
- **Live picture:** `http://<address of the board>:8080`.

## When something goes wrong

| What you see | Likely cause | What to do |
|---|---|---|
| `No counter found` | Too dark, blurred, a reflection, or the counter is partly outside | Look at the camera picture, correct it, press Find Counter. |
| `The finder model did not run`, `The up/down model did not run` | The download broke off, mostly with weak Wi-Fi | Without a stored result, the board tries again after a minute; otherwise press Find Counter. Improve the Wi-Fi if it happens often. |
| `The counter is not within the frame` | More than a tenth of it is outside the picture | Move the camera. |
| `The camera takes no window`, `Unexpected frame size` | Not an OV2640 | Use an OV2640, or [set the reader up by hand](../components/meter_window_reader/README.md#set-the-crop-zone). |
| The digits change, but Meter Reading does not | Confidence below 70 %, or refused by the validator | See the log: it says why. If the stored value is wrong, use `set_last_valid_value`. |
| Low confidence | A wheel between two digits, a reflection, or a loose crop zone | Wait for the wheel to stop. Then check the light and search again. |
| `task_wdt: esp_task_wdt_reset: task not found` in the log | An ESPHome version without [#24465](https://github.com/esphome/esphome/pull/24465) | It did no harm in the tests. Update ESPHome. |

After a failed search, the finder goes back to the stored result if there is one. The reason then
shows only briefly; the history of "Counter Finder" in Home Assistant keeps it.

All messages: [finder](../components/meter_window_finder/README.md#when-a-search-fails),
[reader](../components/meter_window_reader/README.md#troubleshooting).

## Measured figures

Measured on an AI-On-The-Edge-Cam (ESP32-S3 at 240 MHz, 16 MB flash, 8 MB PSRAM), on a real water
meter, on 29 December 2026. Rows marked * come from a Freenove ESP32-S3 N8R8.

**Automatic setup compared with setup by hand, on the same meter**

| | By hand | By the finder |
|---|---|---|
| Camera window | 432x88 at 932,488 | 480x136 at 912,460 |
| Rotation | 0° | 0.6° |
| Reading | 00240212 | 00240212 |
| Confidence | 72 to 75 % | 71 to 76 % |
| Time per reading | 1.10 s | 1.25 s |

**One reading**

| Step | Time |
|---|---|
| Flash, before the picture (`flash_pre_time`) | 7 s |
| Turn the picture and cut the counter out | 0.35 s |
| Reader model | 0.88 s |
| From the picture to the result | 1.25 s |

**One search**

| Step | Time |
|---|---|
| Decode the whole picture | 0.84 s |
| Download the finder model, 344 KB | about 2 s; 26 to 33 s on weak Wi-Fi * |
| Finder model, for each of three looks | 1.2 s |
| Download the up/down model, 39 KB | 0.9 s |
| Up/down model, for each of two runs | 0.12 s * |

During a search the board stops doing anything else for up to 1.6 s at a time.

**Memory**

| | Free while reading | Lowest, during the search |
|---|---|---|
| Internal RAM (298 KB) | 117 KB | 65 KB |
| PSRAM (8 MB) | 6.6 MB | 1.7 MB |

The models work in PSRAM: the reader in 1.10 MB, always; the finder in 2.43 MB and the up/down
model in 0.52 MB, only during a search. The firmware of the test, which had more in it than the
sample, was 2.15 MB.

**Downloads \*:** 31 of 35 completed. The other 4 broke off, on weak Wi-Fi; the board freed the
memory each time and went on working. None of the 35 caused a crash or a restart.

## Limits

- One real meter and one camera position have been tested, not yet over days or weeks.
- The reader model makes mistakes, and can be wrong with a high confidence. Its accuracy on several
  test sets is in the [reader's guide](../components/meter_window_reader/README.md#accuracy). There
  is no figure for unfamiliar meters.
- Readings are most difficult while several wheels turn together, from 240219 to 240220 for example.
- The finder can be wrong without noticing. That is why you check the picture after a search.
- `Meter Reading` can be slightly off for counters above 16,777,216; `Meter Reading Digits` is exact.
- The models were trained partly on public photo sets whose terms may restrict their use, above all
  a commercial one. See [Data](https://github.com/nliaudat/meternet/blob/main/docs/data.md) in
  meternet.

## For developers

**How the finder hands over to the reader.** It puts the reader on hold, sets the camera window, and
waits for a frame of exactly that size. Only then does it write the zone to the reader's
`crop_zones_global`, set the rotation, and let the reader go. The zone is in pixels of the rotated
window, not of the whole picture.

**Camera window rules.** For the OV2640 at 1600x1200 or 800x600, the finder keeps offsets in steps
of 4 pixels, the width in steps of 16 and the height in steps of 8, all within the frame.

**Tests on a PC**, with `g++`, numpy and Pillow:

```bash
python tests/components/meter_window_finder/test_counter_finder.py
python tests/components/meter_window_reader/test_window_cut.py
```

They compare the calculations of the board with Python versions of those used to train the models.

**Build tests** for the ESP32 and the ESP32-S3 are in
[tests/components/meter_window_finder](../tests/components/meter_window_finder).

**Is the picture cut out as in training?** The reader's
[`window_dump`](../components/meter_window_reader/README.md#compare-the-window-with-the-pc) option
logs a frame, and `tools/compare_meter_window.py` checks it on a PC.
