tflite_wake_word
================

Wake word detection with the YAML and model manifests of ESPHome's
``micro_wake_word``, built on ``tflite_audio`` and :doc:`tflite_micro_runtime`.

Why it exists: ESPHome's ``micro_wake_word`` needs ``esp-tflite-micro`` 1.4.1
and does not build next to the runtime's 1.4.4. This component runs every wake
word model on the shared runtime, so wake words, image models and other audio
models live in one firmware and take the shared invoke lock. It has its own
name, so ESPHome's component is left alone.

Configuration
-------------

.. code-block:: yaml

    external_components:
      - source: {type: local, path: components}

    tflite_wake_word:
      id: tww
      microphone: my_mic
      models:
        - model: okay_nabu
        - model: hey_jarvis
          probability_cutoff: 0.9
      vad:
      on_wake_word_detected:
        - voice_assistant.start:
            wake_word: !lambda return wake_word;

    voice_assistant:
      microphone: my_mic
      on_end:
        - tflite_wake_word.start:

The options are those of ``micro_wake_word``, with the same defaults:
``models`` (``model``, ``id``, ``probability_cutoff``, ``sliding_window_size``,
``internal``), ``vad``, ``microphone``, ``stop_after_detection``,
``on_wake_word_detected``, ``task_core``, ``task_stack_in_psram``,
``prefer_internal_ram`` and ``ring_buffer_duration``. All models must share
one feature step size. A model is a manifest: a name of the official
repository (``okay_nabu``), a ``github://`` or ``http`` URL, or a local file.
Version 1 manifests are converted. Moving a configuration over means renaming
``micro_wake_word:`` and its actions.

Two options per wake word model come from esphome/esphome#23387:

- ``output_index`` (0-255, default 0): the class to detect in a model whose
  output holds several, ``[1, N]``. int8 outputs are accepted as well as uint8.
- ``inference_interval`` (1-255): for a model without internal state, keep the
  latest input window and run the model on it every so many feature slices.

Actions and conditions: ``tflite_wake_word.start``, ``tflite_wake_word.stop``,
``tflite_wake_word.is_running``, ``tflite_wake_word.enable_model``,
``tflite_wake_word.disable_model`` and ``tflite_wake_word.model_is_enabled``.

With voice_assistant
--------------------

``voice_assistant``'s ``micro_wake_word:`` option only takes ESPHome's own
component, so this one starts the pipeline from ``on_wake_word_detected`` as
above. What goes through that option is not available: the wake word list and
choices in Home Assistant, ``wake_word_audio``, and switching the voice
activity model off during a conversation. ``stop_after_detection`` (on by
default) frees the microphone for the pipeline; ``on_end`` starts detection
again.

How it works
------------

- One ``tflite_audio`` engine captures the audio and computes the spectrogram
  features on its own task; ``task_core``, ``task_stack_in_psram`` and
  ``ring_buffer_duration`` apply to it.
- Each model, and the voice activity model, is a ``tflite_audio`` detector. The
  engine's task loads a model when it starts listening and frees it when it
  stops, so a disabled wake word takes no RAM.
- The manifest's ``tensor_arena_size`` seeds the arena. If the model does not
  load with it, the detector retries once with twice the size.
  ``prefer_internal_ram`` places the arenas in internal RAM when they fit; the
  model data stays in flash.
- The voice activity model only gates: it never reports a detection itself.
- A detection counts when the sliding window's average is above the cutoff and
  the voice activity model's average is above its own. A detection without
  voice activity is logged and dropped; the window keeps its probabilities.
- The enabled state of each model is saved to flash, under the key
  ``micro_wake_word`` uses for the same model ``id``. Only the first model is
  enabled on the first boot; the state of ``internal`` models is not saved.

Not implemented: the runtime-model API of ``micro_wake_word`` (models added at
run time from Home Assistant).

Dependencies
------------

- ``microphone``, ``tflite_audio``, ``tflite_micro_runtime`` (auto-loaded)
- ``espressif/esp-tflite-micro`` 1.4.4 and ``esphome/esp-micro-speech-features``
  1.2.3 (IDF components)

Tests: ``tests/components/tflite_wake_word`` builds two wake words with the
voice activity model and the model actions, and a configuration that starts
``voice_assistant``.
