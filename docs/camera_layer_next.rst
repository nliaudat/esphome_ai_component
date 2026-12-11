.. SPDX-License-Identifier: Apache-2.0 OR MIT

camera_layer_next
=================

**Status: test overlay for the `next` branch.**

This branch exercises the camera-layer pull requests together:

- `camera_decoder` ([esphome#22767](https://github.com/esphome/esphome/pull/22767))
  adds ``camera/decoder.h`` and ``PIXEL_FORMAT_RGB888`` / ``PIXEL_FORMAT_CBYCRY``.
- `camera_image` ([esphome#22766](https://github.com/esphome/esphome/pull/22766))
  adds a display image platform and ``camera::COMPONENT_REQUESTER``. It calls
  ``cg.static_buffer(psram=...)``, which needs
  [esphome#22334](https://github.com/esphome/esphome/pull/22334): not in the
  2026.11 releases (``TypeError`` on ``psram``), included in 2026.12.0.
- `esp32_camera` window warning
  ([esphome#22768](https://github.com/esphome/esphome/pull/22768)) warns at
  config time when a ``window`` reaches past the ``resolution``.

The local ``camera`` component
------------------------------

``components/camera/`` in this repository is a copy of the ``camera`` component
with the additions of both PRs. It was needed while each PR carried only its own
change to ``camera.h``; their camera files are now identical to this copy.
The configurations and build fixtures load ``camera`` and the other camera
components (``camera_decoder``, ``camera_encoder``, ``camera_image``) from the
copies in ``components/`` (see ``components/VENDORED.md``).

Remove the copies, and their names from the configurations, once the two PRs
are merged and ESPHome carries both changes.

Fixtures
--------

- ``tests/components/camera_image/`` — the ``image:`` platform from #22766,
  including resize, crop, rotation and the ``on_image`` / ``on_error`` hooks.
- ``tests/components/camera_integration/`` — one camera feeding
  ``camera_image`` and both ``*_runner`` readers through a shared
  ``camera_decoder``, which is the coexistence proof.
- ``tests/components/esp32_camera_window/`` — loads ``esp32_camera`` from
  the #22768 PR head (not copied) with a window that reaches past the frame,
  and checks the warning.
- ``tests/components/analog_gauge_reader_runner/`` and
  ``tests/components/ssocr_reader_runner/`` — the readers on the overlay.

Requester note
--------------

``camera_image`` and the upstream ``analog_gauge_reader`` (:pr:`22989`) and
``ssocr_reader`` (:pr:`23000`) request frames with ``COMPONENT_REQUESTER``, so
those frames are not sent to the API or the web server. The local ``*_runner``
readers still use ``camera::IDLE``; consider moving them to ``COMPONENT_REQUESTER`` once the camera
header is unified in ``dev``.
