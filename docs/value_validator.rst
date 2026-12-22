.. SPDX-License-Identifier: Apache-2.0 OR MIT

value_validator
===============

**Status: Active**

The ``value_validator`` component provides reading validation for meter readers. It eliminates outliers, prevents impossible value jumps, and supports dial-aware digit correction when combined with ``analog_gauge_reader_legacy``.

Configuration
-------------

.. code-block:: yaml

    value_validator:
      id: my_validator
      allow_negative_rates: false
      max_absolute_diff: 100
      max_flow_rate: 0
      flow_margin: 1
      confirmation_time: 5min
      enable_smart_validation: true
      high_confidence_threshold: 0.90
      per_digit_confidence_threshold: 0.85
      strict_confidence_check: false
      first_reading_digit_threshold: 0.70
      max_consecutive_rejections: 10
      small_negative_tolerance: 5
      persist_state: false
      enable_dial_correction: true

Configuration Variables
-----------------------

- **id** (*Required*): The ID of this component.
- **allow_negative_rates** (*Optional*): Allow decreasing readings. Default: false.
- **max_absolute_diff** (*Optional*): Largest change accepted from a single frame. Default: 100.
- **max_flow_rate** (*Optional*): Largest change per minute, in units of the last digit. Default: 0 (disabled).
- **flow_margin** (*Optional*): Units added to the flow limit. Default: 1.
- **max_consecutive_rejections** (*Optional*): Confident, agreeing frames needed to accept a value outside the limits. Default: 10.
- **confirmation_time** (*Optional*): Time those frames must span. Default: 5min.

``max_rate_change``, ``smart_validation_window`` and ``max_history_size`` are deprecated and have no effect.

A value is published exactly as it was read, or the frame is rejected. See the component README for the full rules.

Dependencies
------------

- None (standalone component)
