.. SPDX-License-Identifier: Apache-2.0 OR MIT

Migrating an old configuration
==============================

The TFLite helper is now split into separate components, and several options
moved. An old configuration (one with ``tflite_micro_helper``, or with the
rotation or ``camera_window`` on ``esp32_camera_utils``) needs the changes below.

Migration tool
--------------

`tools/migrate_config.html <../tools/migrate_config.html>`_ converts a
configuration. Open the file in a browser (it runs offline, nothing is
uploaded), paste or open your YAML, press **Convert**, then check the result:

.. code-block:: console

    esphome config my_config.yaml

The tool edits the text line by line, so comments, substitutions and
``!include`` lines are kept. It lists every change it made, and in orange
what it could not do for you. The changes it makes are those of the table below.

What changes
------------

ESPHome **2026.12.0** or later is required.

.. list-table::
    :header-rows: 1

    * - Old configuration
      - New configuration
    * - ``external_components`` with a ``components:`` list
      - One source, no list:
        ``- source: github://nliaudat/esphome_ai_component``. The
        components a configuration uses, and the ones they need, are loaded
        automatically. Sources of other repositories stay as they are.
    * - ``tflite_micro_helper:``
      - ``tflite_micro_runtime:``, with the same ``id``, ``model``,
        ``compressed``, ``tensor_arena_size`` and ``debug``.
    * - ``model_type: image`` on the model entry
      - Removed: the component that uses the model sets it.
    * - ``model: {type: sdcard, sd_mmc_card_id: ..., path: /models/x.tflite}``
      - ``model: {type: filesystem, path: /sdcard/models/x.tflite, file: models/x.tflite}``.
        The path is the absolute path on the device; ``file`` is the same model
        on the build machine. Keep the ``sd_mmc_card:`` block.
    * - ``meter_reader_tflite: model: "file.tflite"``
      - Declare the file in ``tflite_micro_runtime`` and use
        ``model: <runtime id>``.
    * - ``tensor_arena_size`` on ``meter_reader_tflite``
      - On the ``tflite_micro_runtime`` entry.
    * - ``input_type``, ``input_channels``, ``input_width``, ``input_height``,
        ``output_processing``, ``scale_factor``, ``invert`` on
        ``meter_reader_tflite``
      - Removed: read from the model. ``input_order`` and ``normalize`` stay on
        ``meter_reader_tflite``.
    * - ``esp32_camera_utils: rotation`` (and ``enable_rotation``)
      - ``meter_reader_tflite: rotation``. Any angle; 0/90/180/270 are the
        fast ones.
    * - ``esp32_camera_utils: camera_window``
      - ``esp32_camera: window:``. A top-level ``esp32_camera:`` block with only
        ``window:`` merges into the camera of the board package. The numbers
        change meaning: the old window was in full-sensor pixels, the new one is
        in pixels of ``esp32_camera.resolution``. Scale them by resolution /
        sensor size (the tool does it when given the sensor and the resolution),
        or set ``resolution`` to the full sensor frame (``1600x1200`` for an
        OV2640) to keep them.
    * - ``esp32_camera_utils:`` block
      - Not needed: ``meter_reader_tflite`` loads and configures it. Keep it
        only for ``scaler`` or ``cropper``, or without a meter reader. Its
        ``debug`` and ``debug_memory`` are covered by ``debug_camera`` and
        ``debug_memory`` on ``meter_reader_tflite``.
    * - ``analog_reader:``
      - ``analog_gauge_reader_legacy:`` (same options). Its controls package is
        ``components/analog_gauge_reader_legacy/analog_gauge_reader_controls.yaml``
        and expects the ID ``${id_prefix}_analog_gauge_reader``.
    * - ``ssocr_reader:``
      - ``ssocr_reader_legacy:`` (same options). The new ``ssocr_reader`` is a
        different component, see :doc:`ssocr_reader_runner`.
    * - ``micro_wake_word`` with ``tflite_model:``
      - The ESPHome ``micro_wake_word`` component and its ``models:`` list.
        Not converted by the tool.

Example
-------

.. code-block:: yaml

    # Old configuration
    external_components:
      - source:
          type: git
          url: https://github.com/nliaudat/esphome_ai_component
          ref: main
        components: [meter_reader_tflite, tflite_micro_helper, esp32_camera_utils,
                     flash_light_controller, value_validator]

    tflite_micro_helper:
      - id: digit_model
        model_type: image
        model: "models/digit_recognizer_v40_quantized_integer_quant_uint8.tflite"

    esp32_camera_utils:
      id: camera_utils
      camera_id: my_camera
      camera_window:          # full-sensor pixels (OV2640: 1600x1200)
        offset_x: 400
        offset_y: 200
        width: 800
        height: 600
      enable_rotation: true
      rotation: 270

    meter_reader_tflite:
      id: meter_reader
      model: digit_model
      camera_id: my_camera
      tensor_arena_size: 512KB

.. code-block:: yaml

    # New configuration
    external_components:
      - source: github://nliaudat/esphome_ai_component

    tflite_micro_runtime:
      - id: digit_model
        model: "models/digit_recognizer_v40_quantized_integer_quant_uint8.tflite"
        tensor_arena_size: 512KB

    esp32_camera:
      window:                 # pixels of resolution: 640x480, the same area
        offset_x: 160
        offset_y: 80
        width: 320
        height: 240

    meter_reader_tflite:
      id: meter_reader
      model: digit_model
      camera_id: my_camera
      rotation: 270

Keeping the old meter reader
----------------------------

The previous meter reader is still available as the
``legacy_meter_reader_tflite`` component, as shown in the README.
