.. SPDX-License-Identifier: Apache-2.0 OR MIT

tflite_micro_runtime
====================

**Status: Active** — split-component series (upstream PRs
:pr:`21282`–:pr:`21288`, :pr:`23037` and :pr:`23267`).

The ``tflite_micro_runtime`` component owns everything about a TFLite Micro
model: source resolution, loading, CRC32 verification, the tensor arena, the
operator resolver, the interpreter, input preprocessing and output
post-processing. It supports two model types:

- **image**: single-shot inference models (4D input tensor ``[1, H, W, C]``)
- **audio**: streaming inference models (3D input tensor ``[1, frames, features]``)

The component is ``MULTI_CONF``: declare one entry per model and reference it by
ID from a consumer such as ``meter_reader_tflite``.

The runtime is split into nine cooperating components. Only
``tflite_micro_runtime`` is configured by the user; the other eight are loaded
automatically:

.. list-table::
    :header-rows: 1

    * - Component
      - Role
    * - ``tflite_micro_runtime``
      - Runtime entry point: arena, interpreter, preprocessing, post-processing
    * - ``tflite_model_source``
      - Model source resolution (local, ``github://``, ``http(s)://``), metadata parsing
    * - ``tflite_model_io``
      - Model file reader library
    * - ``tflite_invoke_lock``
      - Lock shared by every model invocation
    * - ``tflite_op_processor``
      - Operator table, resolver sizing, ESP-NN kernel registration
    * - ``tflite_memory_handler``
      - PSRAM-aware tensor arena allocator
    * - ``tflite_output_processor``
      - Output decoding (argmax, softmax, QAT quantized, auto-detect)
    * - ``tflite_model_loader``
      - Loader, CRC32 verification and ``ModelHandler`` facade
    * - ``tflite_model_debug``
      - Optional verbose model diagnostics, enabled by ``debug: true``

Requirements
------------

- ESPHome **2026.12** or later.
- ESP32 target (the component is ``only_on_esp32``).
- The model buffer is emitted 16-byte aligned with the ``align`` parameter of
  ``progmem_array()`` (upstream :pr:`22620`, in ESPHome 2026.12), because TFLM
  reads it in place as a flatbuffer. ESPHome 2026.11 does not have ``align``.

Installation
------------

While the series is unmerged, this repository ships a copy of the nine
components (see ``components/VENDORED.md``). The ``tflite_micro_runtime`` copy
comes from :pr:`23267`, which is the :pr:`21288` runtime core plus its results
layer (``on_result``):

.. code-block:: yaml

    external_components:
      - source: github://nliaudat/esphome_ai_component

Do not list the components: ``tflite_micro_runtime`` (or a model kind such as
``tflite_image``) auto-loads the other eight. A ``components:`` list would hide
them, because ESPHome then loads nothing else from that source. Once the
components ship inside ESPHome, the entry is not needed at all.

Configuration
-------------

.. code-block:: yaml

    # One entry per model (MULTI_CONF); an `id:` is required on each.
    tflite_micro_runtime:
      # Image model (single-shot inference)
      - id: my_digit_model
        model: "models/digit_recognizer_v40_quantized_integer_quant_uint8.tflite"
        debug: false

      # Audio model (streaming inference)
      - id: my_wake_word
        model: "github://esphome/micro-wake-word-models/models/v2/okay_nabu.json"
        probability_cutoff: 0.7
        sliding_window_size: 10

    # Consumer: reference the runtime entry by ID
    meter_reader_tflite:
      id: my_meter_reader
      model: my_digit_model
      camera_id: my_camera

Concurrent models
-----------------

Each entry has its own lock, and all entries share one lock around the model
invocation: the optimized ESP-NN kernels keep their scratch buffers in globals,
so only one model runs at a time. A model on the main loop waits for an
inference running in another task. Code that reaches a model from a log callback
during an invocation is refused if that model is busy, instead of blocking.
Components with their own interpreter, such as ESPHome's own
``micro_wake_word``, are not covered; this repository's :doc:`tflite_wake_word`
runs on the runtime and is.

Model sources
-------------

The ``model:`` option accepts a local path, a git shorthand or an HTTP URL, and
may also be written as a mapping:

.. list-table::
    :header-rows: 1

    * - Source
      - Example
    * - Local file
      - ``model: "models/digit_recognizer.tflite"``
    * - Git shorthand
      - ``model: "github://owner/repo/path/model.tflite[@ref]"``
        (``gitlab://`` and ``codeberg://`` work the same way)
    * - HTTP(S) model file
      - ``model: "https://example.com/models/digit.tflite"``
    * - HTTP(S) JSON manifest
      - ``model: "https://example.com/models/digit.json"`` — any URL that does
        not end in ``.tflite`` is read as a JSON object with a ``model`` field

Everything the runtime needs is read from the ``.tflite`` file itself: the
input shape, data type, channel count, operator list and an arena estimate. A
``.txt`` report next to the model is not read. Values the model cannot supply,
such as ``output_processing`` or ``scale_factor``, are set in YAML on the kind
entry, and a hand-tuned arena with ``tensor_arena_size``.

Configuration variables
-----------------------

**Common**

- **id** (*Required*): ID of this runtime entry.
- **model** (*Required*): Model source (see `Model sources`_).
- **tensor_arena_size** (*Optional*): Tensor arena size, e.g. ``"110KB"``.
  Range 8 KB–2000 KB. For image models it defaults to an estimate computed from
  the model's peak activations; the device then measures what the model needs
  and allocates that.
- **debug** (*Optional*, boolean): Enable verbose model logging. Defaults to
  ``false``.

.. note::

    There are two ways to declare a model, and no ``model_type`` option:

    * **Kind entry (recommended for new work).** The kind component is the
      configuration key: ``tflite_image``, ``tflite_detection``,
      ``tflite_segmentation``, ``tflite_pose``, ``tflite_tabular``,
      ``tflite_text``, ``tflite_audio`` or ``tflite_camera``. It auto-loads
      ``tflite_micro_runtime`` in the background, calls ``declare_model()`` and
      attaches its input pipeline and output decoder. Do not add a
      ``tflite_micro_runtime`` entry for the same model.
    * ``tflite_camera`` is the camera variant: it listens to an
      ``esp32_camera``, decodes each JPEG through ``camera_decoder``, scales the
      whole frame into the model input and fires ``on_result``. It runs one
      model on one frame; it is not a multi-crop reader. For several dials out
      of one frame, use ``meter_reader_tflite`` with zone crops.
    * **Plain runtime entry.** ``tflite_micro_runtime`` on its own stays valid
      for a consumer that fills the input tensor itself, such as this
      repository's ``meter_reader_tflite``. The
      consumer reads ``input_tensor()`` / ``output_tensor()`` or calls
      ``run_inference_on_buffer()``.

.. code-block:: yaml

    # Kind entry: the input pipeline and output decoder come with it.
    tflite_image:
      - id: my_digit_model
        model: "models/digit_recognizer_v40_quantized_integer_quant_uint8.tflite"
        input_order: RGB
        normalize: false

**Image models**

These keys belong to the ``tflite_image`` kind entry, not to the runtime.

- **input_type** (*Optional*): ``uint8`` or ``float32``. Taken from the model's
  input tensor.
- **input_channels** (*Optional*): 1–4.
- **input_width** / **input_height** (*Optional*): 8–512.
- **input_order** (*Optional*): ``RGB``, ``BGR`` or ``GRAY``. Forced to
  ``GRAY`` when the model has a single input channel.
- **output_processing** (*Optional*): ``argmax`` (default), ``softmax``,
  ``qat_quantized`` or ``auto_detect``. The legacy names ``direct_class``
  (→ ``argmax``), ``logits``, ``logits_jomjol``, ``softmax_jomjol`` and
  ``experimental_scale`` (→ ``softmax``) are still accepted.
- **scale_factor** (*Optional*): 0.1–100.0. Defaults to ``1.0``.
- **normalize** (*Optional*, boolean): ``true`` scales pixels to 0-1, ``false``
  passes them as 0-255. Without it, ``mean`` or ``std``, the values follow the
  model's input quantization: 0-1 or -1 to 1 when it says so, else 0-255.
- **mean** / **std** (*Optional*, float, 0-255 pixel scale): The model receives
  ``(pixel - mean) / std``. Not with ``normalize``.
- **invert** (*Optional*, boolean): Invert pixel values.

**Audio models**

- **probability_cutoff** (*Optional*): Detection threshold, 0–100 %.
- **sliding_window_size** (*Optional*): Positive integer.
- **features_step_size** (*Optional*): 0–30.
- **feature_count** (*Optional*): 10–80. Taken from the model when omitted.

Auto-detection
--------------

Values come from two places:

1. The model's own input tensor, which is authoritative for the input shape,
   data type and channel count (and for ``feature_count`` on audio models).
2. The YAML values above, for what the model cannot provide
   (``output_processing``, ``scale_factor``, ``normalize``, ``invert``, the
   arena size, audio parameters). Without them, the documented defaults apply.

Neither the file name nor a ``.txt`` report next to the model is read.

An image model whose input is not ``[1, H, W, C]``, an audio model whose input
is not ``[1, frames, features]``, or a model that needs an operator missing from
esp-tflite-micro 1.4.4 is rejected during validation, with the offending
operator names listed.

Model caching
-------------

- ``github://`` sources are cloned into the ESPHome external-components cache
  and re-fetched when their ``refresh`` interval expires.
- HTTP sources are downloaded into the shared external-files cache; a ``304``
  revalidation keeps the cached model.
- The model is verified against the CRC32 computed at build time before the
  interpreter is created.

Dependencies
------------

- ``esp32`` (required)
- ``tflite_model_source`` (required; the others are auto-loaded)
- ``espressif/esp-tflite-micro`` 1.4.4 (IDF component). ESPHome's
  ``micro_wake_word`` needs 1.4.1 and does not build in the same configuration;
  use :doc:`tflite_wake_word` for wake words
- ``espressif/esp-nn`` 1.6.0 (IDF component)
- ``esphome/esp-micro-speech-features`` 1.2.3 (audio models only)

Migration from ``tflite_micro_helper``
--------------------------------------

The monolithic ``tflite_micro_helper`` was replaced by this split series. The
consumer syntax is unchanged: it still references a model entry by ID.

.. code-block:: yaml

    # Before
    tflite_micro_helper:
      - id: my_digit_model
        model_type: image
        model: "digit_recognizer.tflite"

    # After
    tflite_micro_runtime:
      - id: my_digit_model
        model: "digit_recognizer.tflite"

``tflite_micro_helper`` was removed from this repository in the split-component
migration: image models use :doc:`tflite_micro_runtime` and wake word models use
:doc:`tflite_wake_word`, built on ``tflite_audio`` and the same runtime. The
old page in :doc:`tflite_micro_helper` keeps the former configuration and the
migration examples.
