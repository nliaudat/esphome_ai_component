.. SPDX-License-Identifier: Apache-2.0 OR MIT

espdl_runtime
=============

**Status: alpha.** Compiled for the ESP32 and ESP32-S3; not run on a board.

The ``espdl_image`` component runs an `ESP-DL <https://github.com/espressif/esp-dl>`__
image model (``.espdl``) for ``meter_reader_tflite``, whose ``model:`` takes the ID
of either an ``espdl_image`` or a :doc:`tflite_micro_runtime` entry. ``espdl_image``,
``espdl_runtime`` and ``image_fill`` are copies of ESPHome pull requests
(``components/VENDORED.md``).

Requires ESPHome **2026.12** or later.

Configuration
-------------

.. code-block:: yaml

    external_components:
      - source: github://nliaudat/esphome_ai_component

    espdl_image:
      - id: digit_model
        model: "models/digit_recognizer_v43_esp32s3.espdl"  # the file for your chip

    meter_reader_tflite:
      model: digit_model
      # ... camera, crop zones, sensors, as with a TFLite model

To switch from TFLite Micro, replace the ``tflite_micro_runtime`` entry by an
``espdl_image`` entry with the same ``id``. A plain ``espdl_runtime`` entry is
refused: it does not convert the camera's pixels to the model's input.

One file per chip
-----------------

The order of the weights in an ``.espdl`` file depends on the chip it was exported
for.

.. list-table::
    :header-rows: 1

    * - Chip
      - esp-ppq target
      - v43 file
    * - ESP32
      - ``c``
      - ``digit_recognizer_v43_esp32.espdl``
    * - ESP32-S3
      - ``esp32s3``
      - ``digit_recognizer_v43_esp32s3.espdl``

A file for the wrong kind of chip gives the same class for every digit: the ESP32
file reads ``88888888`` on an ESP32-S3. ``esphome config``, ``compile`` and ``run``
stop with an error instead. The check tells the ESP32-S3, ESP32-P4 and ESP32-S31
exports from the others. It does not tell an S3 export from a P4 export, and it
cannot read an encrypted model.

Configuration variables
-----------------------

- **id** (*Required*): The ID to give to ``meter_reader_tflite: model:``.
- **model** (*Required*): Local path, git shorthand or ``http(s)`` URL of an
  ``.espdl`` file, built into the firmware.
- **input_order** (*Optional*): ``RGB`` (default) or ``BGR``.
- **mean**, **std** (*Optional*, float): The model's input is
  ``(pixel - mean) / std``. Default to ``0`` and ``255``, for a model trained on
  values from 0 to 1.
- **invert** (*Optional*, boolean): Invert the pixels. Defaults to ``false``.
- **output_processing** (*Optional*): ``argmax`` (default), ``softmax``,
  ``qat_quantized`` or ``auto_detect``. Use ``argmax`` for a model ending in softmax.
- **scale_factor** (*Optional*, float): Divides the class index. Defaults to ``1.0``.
- **param_copy** (*Optional*, boolean): With PSRAM, copy the weights there.
  Defaults to ``true``. ``false`` leaves them in flash: less RAM, slower.
- **max_internal_size** (*Optional*, int): Bytes of internal RAM for tensors when
  the board has PSRAM. Defaults to ``0``.
- **debug** (*Optional*, boolean): Log the ESP-DL memory and per-layer profile
  after loading. Defaults to ``false``.

Limits
------

- One input and one output. The input is a 1 x H x W x C image (1 or 3 channels),
  int8 or int16.
- One build of ``meter_reader_tflite`` uses one runtime.
- The model cannot be read from a filesystem or stored compressed.
- The runtime reports no memory figures: the tensor arena and arena efficiency
  sensors read 0.

Performance
-----------

The v43 model on the same ESP32-S3 camera, 8 digits (2026-12-26, measured with
this repository's earlier ``espdl_runtime``):

.. list-table::
    :header-rows: 1

    * -
      - TFLite Micro
      - ESP-DL
    * - Inference
      - 170 ms
      - 179 ms
    * - Whole cycle
      - 405 ms
      - 400 ms
    * - Model working memory
      - 63,600 B
      - 175,952 B
    * - Firmware flash
      - 1,503,351 B
      - 2,349,066 B

TFLite Micro is as good or better on this board. The setup and all measurements are
in ``components/espdl_runtime/PERFORMANCE.md``.
