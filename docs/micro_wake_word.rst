micro_wake_word (on tflite_audio)
=================================

A drop-in replacement for ESPHome's ``micro_wake_word``, built on
``tflite_audio`` and :doc:`tflite_micro_runtime`. A config that loads this
repository's components gets it in place of the built-in one: the YAML, the
model manifests, the actions and the ``voice_assistant`` link are unchanged.

Why it exists: ESPHome's component needs ``esp-tflite-micro`` 1.4.1 and does
not build next to the runtime's 1.4.4. This one runs every wake word model on
the shared runtime, so wake words, image models and other audio models live in
one firmware and take the shared invoke lock.

Configuration
-------------

.. code-block:: yaml

    external_components:
      - source: {type: local, path: components}

    micro_wake_word:
      id: mww
      microphone: my_mic
      models:
        - model: okay_nabu
        - model: hey_jarvis
          probability_cutoff: 0.9
      vad:
      on_wake_word_detected:
        - logger.log: "Wake word detected"

    voice_assistant:
      microphone: my_mic
      micro_wake_word: mww

Every option of the upstream component is accepted, with the same defaults:
``models`` (``model``, ``id``, ``probability_cutoff``, ``sliding_window_size``,
``internal``), ``vad``, ``microphone``, ``stop_after_detection``,
``on_wake_word_detected``, ``task_core``, ``task_stack_in_psram``,
``prefer_internal_ram`` and ``ring_buffer_duration``. All models must share
one feature step size, as upstream. A model is a manifest: a name of the official repository
(``okay_nabu``), a ``github://`` or ``http`` URL, or a local file. Version 1
manifests are converted.

Two options per wake word model come from esphome/esphome#23387:

- ``output_index`` (0-255, default 0): the class to detect in a model whose
  output holds several, ``[1, N]``. int8 outputs are accepted as well as uint8.
- ``inference_interval`` (1-255): for a model without internal state, keep the
  latest input window and run the model on it every so many feature slices.

Actions and conditions: ``micro_wake_word.start``, ``micro_wake_word.stop``,
``micro_wake_word.is_running``, ``micro_wake_word.enable_model``,
``micro_wake_word.disable_model`` and ``micro_wake_word.model_is_enabled``.

How it works
------------

- One ``tflite_audio`` engine captures the audio and computes the spectrogram
  features on its own task; ``task_core``, ``task_stack_in_psram`` and
  ``ring_buffer_duration`` apply to it.
- Each model, and the voice activity model, is a ``tflite_audio`` detector. The
  engine's task loads a model when it starts listening and frees it when it
  stops, so a disabled wake word takes no RAM.
- The manifest's ``tensor_arena_size`` seeds the arena. If the model does not
  load with it, the detector retries once with twice the size, as upstream does.
  ``prefer_internal_ram`` places the arenas in internal RAM when they fit; the
  model data stays in flash.
- The voice activity model only gates: it never reports a detection itself.
- A detection counts when the sliding window's average is above the cutoff and
  the voice activity model's average is above its own. A detection without
  voice activity is logged and dropped; the window keeps its probabilities.
- The enabled state of each model is saved to flash under the same key as
  upstream, so the choices made in Home Assistant survive the switch. Only the
  first model is enabled on the first boot; ``internal`` models are not listed
  to Home Assistant and their state is not saved.

Differences from ESPHome's component
------------------------------------

- The runtime-model API of upstream (models added at run time from Home
  Assistant) is not implemented; ``voice_assistant`` does not use it.
- ``DetectionEvent.partially_detection`` is never set.
- After ``stop()``, ``is_running()`` stays true until every detector has
  stopped, as upstream's does until its task ends.

Dependencies
------------

- ``microphone``, ``tflite_audio``, ``tflite_micro_runtime`` (auto-loaded)
- ``espressif/esp-tflite-micro`` 1.4.4 and ``esphome/esp-micro-speech-features``
  1.2.3 (IDF components)

Tests: ``tests/components/micro_wake_word`` builds two wake words with the
voice activity model, and a ``voice_assistant`` configuration with
``wake_word_audio``.
