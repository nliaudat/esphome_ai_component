.. SPDX-License-Identifier: Apache-2.0 OR MIT

Calibrating a Meter Reader
==========================

A practical order of work for digits (``meter_reader_tflite``) and dials (``analog_reader``), and what to check when readings are poor.

Everything here comes from calibrating one water meter twice (ESP32-S3, OV2640). Your camera, light and meter may behave differently, so treat each point as something to check, not as the cause.

1. Before you start
-------------------

Pause processing while you change settings and take photos, so that wrong values cannot reach your statistics:

- Turn on **Pause AI Processing** and **Pause Analog Processing**, and check them again after each reboot. While paused, no readings are made at all.
- Keep the validator active for digit readings. It does not check **Analog Total**: ``analog_reader`` publishes that value directly and only passes its fraction to the validator.

Resume processing for the checks in sections 4 and 5. From then on, test readings reach the long-term statistics of the total sensor. Correct them afterwards if needed (see section 6).

2. Check the image first
------------------------

Most reading problems can be seen in the image. Before changing crop zones or models, take a photo with the flash on, exactly as a measurement would.

.. list-table::
    :header-rows: 1
    :widths: 35 65

    * - What you see
      - What to check
    * - Image is upside down or mirrored
      - ``vertical_flip`` and ``horizontal_mirror``. These are done in the sensor and cost no CPU. On OV2640, ``camera_window`` offsets refer to the flipped frame.
    * - Colour changes between photos, e.g. sometimes strongly green
      - White balance. Try a fixed ``wb_mode`` (``SUNNY``, ``OFFICE``, ...) instead of ``AUTO``. A slight colour cast matters less than a stable image.
    * - Red dial needles look grey or brown
      - Same as above. With little red in the image, the needles are hard to detect.
    * - Digits are washed out or show bright spots
      - Flash brightness. Try less light; full brightness is not always best.
    * - Image too dark, even with more flash
      - Auto exposure may cancel out a brighter flash. Compare the frame brightness before and after a change.
    * - A coloured spot near the digits
      - LEDs on the board reflected by the meter glass, e.g. a red power LED. Cover them with opaque tape, then check the alignment again (see section 5).
    * - Digits are blurry
      - Focus. Camera modules can differ a lot, so another module may be sharper.
    * - Something covers a digit (air bubble, condensation)
      - Wait or clean it. No calibration fixes this.

To compare images, look at the mean of each colour channel, or enable the **Frame Red/Green/Blue/Brightness** diagnostic sensors (added in :ghissue:`218`) to see them for each measurement. In our case, a good image had a mean red value of 60 to 90, and a bad one had 8.

3. Set the crop zones
---------------------

How to draw the zones with the ``draw_regions`` tool is described on the `Setup <https://github.com/nliaudat/esphome_ai_component/wiki/Setup#set-crop-zones>`__ wiki page. The points below are about where to put them.

- Center each zone on its digit and leave a small margin. Our zones are 46×64 pixels for digits about 50 pixels high.
- Without rotation, digit positions follow the tilt of the meter, so do not reuse the same ``y`` for all zones.
- Test zones without a firmware update, using the ``set_crop_zones`` action.
- Larger zones cost processing time, see `Crop Zones and Performance <https://github.com/nliaudat/esphome_ai_component/wiki/Crop-Zones-and-Performance>`__.
- **If the digit row is tilted, rotate the image.** Set ``rotation`` on ``meter_reader_tflite`` to the angle that makes the row level: negative if the row falls to the right. Then define the crop zones on the rotated image. On our meter, a tilt of 13° made the last digit unreliable even with a stable image. Rotated by -13°, it was right on 18 of 18 test photos instead of 10, and the confidence rose from about 80 % to 90-99 %.
- Angles other than 90, 180 and 270 need the fix from :ghissue:`217`. Before it, they were ignored without a message.
- The rotated image is larger than the camera window (951×795 for 832×624 at 13°) and has black corners. It needs PSRAM, and on our ESP32-S3 it added about 0.3 s per reading.

4. Calibrate the dials
----------------------

1. Take two or three photos with the dials in different positions. Letting some water run between photos is enough.
2. Read all dials from each photo. Read against the printed scale, not the direction in the image, especially if the image is tilted.
3. Check your readings against each other. For two neighbouring dials whose scales differ by a factor of ten, the finer dial gives the fraction of the coarser one: if the finer dial reads 5.4, the coarser one must be at x.54. Trust the finer dial if they disagree.
4. Set ``crop_x``/``crop_y`` so that the crop is centered on the needle axis. The ring of scale marks shows the center better than the needle does.
5. Set ``angle_offset`` to the difference between the detected and the expected angle. It combines where zero sits on the printed scale (0 if zero points up, 90 if it points right, see the ``analog_reader`` README) and the tilt of the image. If one dial needs a very different correction than the others, recheck its center.

Check the result on the device with processing resumed: compare **Analog Total** with a new photo.

5. Test under real conditions
-----------------------------

- **Only judge scheduled readings.** The ``trigger_inference`` action warms up the flash for a fixed 3 seconds instead of ``flash_pre_time``. Its results can be much worse than those of scheduled readings.
- **Offline results are only a hint.** A photo saved from Home Assistant is not always what the model sees on the device. Confirm on the device.
- **Change one thing at a time** and wait for two or three readings. It is easy to credit the wrong setting otherwise.
- **High confidence does not mean correct.** We saw a wrong reading at 93.8 %. Keep the validator's plausibility checks on.
- **Check the alignment after touching the hardware.** When we taped over an LED, the camera head moved by 8 and 16 pixels. The dials were read wrong until we moved the ``camera_window`` by the same amount.
- **Zones tuned on one digit value are not proven.** A new meter shows only zeros at first. Check again when the digits change.

6. Going live
-------------

1. Set the starting value with **Set Last Valid Value (String)**, including leading zeros, e.g. ``00000``.
2. Turn off both pauses.
3. Watch the first readings and check the long-term statistics.

**Replacing a meter:** with ``state_class: total_increasing``, Home Assistant treats a large drop as a meter reset, and the sum continues. A small drop is not a reset and lowers the sum, so check the statistics around the change. Small errors, for example from test readings, can be corrected with the ``recorder/adjust_sum_statistics`` WebSocket command.
