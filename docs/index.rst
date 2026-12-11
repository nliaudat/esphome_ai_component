.. SPDX-License-Identifier: Apache-2.0 OR MIT

ESPHome AI Components
=====================

This project provides a modular framework for running TensorFlow Lite Micro models and computer vision algorithms on ESP32 devices within the ESPHome ecosystem.

**New in v2.0:** The project has been refactored into modular components for better maintainability and reusability, and the components are committed to ESPHome (upstream PRs :pr:`21282`–:pr:`21288`, :pr:`23037` and :pr:`23267`).

.. toctree::
    :maxdepth: 2
    :caption: Components

    meter_reader_tflite
    tflite_micro_runtime
    tflite_micro_helper
    value_validator
    esp32_camera_utils
    flash_light_controller
    data_collector
    ssocr_reader_runner
    ssocr_reader_legacy
    analog_gauge_reader_runner
    analog_gauge_reader_legacy
    camera_layer_next
    esp_nn_s3_kernels
    calibration

Installation
------------

Requires ESPHome **2026.12** or later.

The TFLite stack is split into nine components submitted to ESPHome. Until
their pull requests are merged, this repository ships a copy of each one (see
``components/VENDORED.md``), so they load from the same ``source`` as the
project components. The runtime auto-loads the other eight.

.. code-block:: yaml

    external_components:
      # Project components
      - source:
          type: git
          url: https://github.com/nliaudat/esphome_ai_component
          ref: next
        components:
          - meter_reader_tflite
          - value_validator
          - esp32_camera_utils
          - flash_light_controller
          # TFLite stack: the runtime plus the components it auto-loads
          - tflite_micro_runtime
          - tflite_model_source
          - tflite_op_processor
          - tflite_memory_handler
          - tflite_output_processor
          - tflite_model_loader
          - tflite_model_debug
          - tflite_model_io
          - tflite_invoke_lock

The repository's root test configurations also load the copies of the camera
components submitted to ESPHome: ``config.yaml`` uses ``camera_decoder``
(:pr:`22767`) and ``tflite_camera`` (:pr:`23211`), and the analog gauge and
seven-segment configurations use ``analog_gauge_reader``
(:pr:`22989`) and ``ssocr_reader`` (:pr:`23000`).

``tflite_micro_helper`` has been **removed**; its page documents the old
component and the migration path. ``micro_wake_word`` is now the upstream
self-contained component (no local runtime dependency).

License
-------

Apache 2.0 OR MIT, at your option.
