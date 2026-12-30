.. SPDX-License-Identifier: Apache-2.0 OR MIT

ESPHome AI Components
=====================

This project provides a modular framework for running TensorFlow Lite Micro and ESP-DL models and computer vision algorithms on ESP32 devices within the ESPHome ecosystem.

**New in v2.0:** The project has been refactored into modular components for better maintainability and reusability, and the components are committed to ESPHome (upstream PRs :pr:`21282`–:pr:`21288`, :pr:`23037` and :pr:`23267`).

.. toctree::
    :maxdepth: 2
    :caption: Components

    meter_reader_tflite
    tflite_micro_runtime
    espdl_runtime
    tflite_wake_word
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
    migration

Installation
------------

Requires ESPHome **2026.12** or later.

.. code-block:: yaml

    external_components:
      - source: github://nliaudat/esphome_ai_component

No component list is needed: ESPHome only compiles the components the
configuration uses, and each one loads what it needs (``tflite_micro_runtime``
brings the eight other TFLite components). Until their pull requests are
merged, the repository ships copies of the components submitted to ESPHome
(see ``components/VENDORED.md``); its copies of ``camera`` and
``camera_encoder`` replace ESPHome's built-in ones.

The repository's root test configurations also load the copies of the camera
components submitted to ESPHome: ``config.yaml`` uses ``camera_decoder``
(:pr:`22767`) and ``tflite_camera`` (:pr:`23211`), and the analog gauge and
seven-segment configurations use ``analog_gauge_reader``
(:pr:`22989`) and ``ssocr_reader`` (:pr:`23000`).

``tflite_micro_helper`` has been **removed**; its page documents the old
component and the migration path. :doc:`tflite_wake_word` runs wake word models with
``micro_wake_word``'s YAML on ``tflite_audio`` and the shared runtime.

A model that should not be stored in the firmware can be downloaded only while it runs, with
``tflite_http_runtime`` (see ``components/tflite_http_runtime/README.md``).

License
-------

Apache 2.0 OR MIT, at your option.
