# Value Validator Component

The `value_validator` component provides robust validation and filtering of meter readings. It eliminates outliers, noise, and impossible jumps by comparing each reading with the last accepted one.

## Features

- **Change Limits**: Rejects readings outside an absolute limit or a flow rate over time
- **Negative Rate Detection**: Optional rejection of decreasing values (e.g., for non-reversible meters)
- **Confirmation**: Accepts a larger change only after several confident, agreeing frames
- **Per-Digit Confidence**: Validates individual digit confidence for multi-digit readings
- **Dial-Aware Correction**: Uses analog dial fraction to correct digit boundary transitions when combined with `analog_gauge_reader_legacy`
- **Multiple Instances**: Support for multiple validator configurations for different readers
- **Optional Usage**: Can be omitted if validation is not required
- **Float Output**: When `USE_ANALOG_GAUGE_READER` or `USE_ANALOG_GAUGE_READER_RUNNER` is enabled, outputs float values combining validated integer digits with dial fractional precision

## Configuration Parameters

You can define a single validator or a list of validators.

### Single Validator
```yaml
value_validator:
  id: my_validator
  allow_negative_rates: false
  debug: false
  # ... other params
```

### Multiple Validators
```yaml
value_validator:
  - id: water_validator
    allow_negative_rates: false
    strict_confidence_check: true

  - id: pressure_validator
    allow_negative_rates: true
    max_flow_rate: 5
    debug: true
```

## Parameter Details

### Limits

- **allow_negative_rates** *(default: false)*: Set to `true` for bidirectional meters (e.g., solar with grid feedback)
- **max_absolute_diff** *(default: 100)*: Largest change accepted from a single frame
- **max_flow_rate** *(default: 0, disabled)*: Largest change per minute, in the units of the last digit. A single frame may change by `max_flow_rate x minutes since the last accepted frame + flow_margin`, and never more than `max_absolute_diff`
- **flow_margin** *(default: 1)*: Units added to the flow limit
- **small_negative_tolerance** *(default: 5)*: Allow negative changes up to this many units when `allow_negative_rates` is `false`
- **enable_smart_validation** *(default: true)*: `false` skips the change limits and the confirmation

### Confirmation

- **max_consecutive_rejections** *(default: 10)*: Agreeing frames needed to accept a value outside the limits. Also the count at which the state turns to `stuck`
- **confirmation_time** *(default: 5min)*: Time those frames must span

### Deprecated

`max_rate_change`, `smart_validation_window` and `max_history_size` are still accepted so that existing configurations build, but have no effect. A percentage of a cumulative index allows almost any jump; use `max_flow_rate`.

### Confidence Settings

- **high_confidence_threshold** *(default: 0.90)*: Needed on every digit to confirm a value, or to accept a first reading at once
- **per_digit_confidence_threshold** *(default: 0.85)*: Minimum confidence for a changed digit
- **strict_confidence_check** *(default: false)*: When `true`, every digit of the first reading must reach `first_reading_digit_threshold`
- **first_reading_digit_threshold** *(default: 0.70)*: Used by `strict_confidence_check`

A first reading below `high_confidence_threshold` is accepted after 3 identical frames. Readers that report one confidence for the whole value (SSOCR) have no per-digit check, and need that confidence to reach `high_confidence_threshold` for a confirmation.

### Persistent State

- **persist_state** *(default: false)*: When enabled, saves `last_valid_reading` to flash across reboots. Prevents the validator from starting fresh after power cycles, avoiding the risk of accepting a bad first reading.

## Integration Examples

### Meter Reader TFLite
```yaml
value_validator:
  id: water_validator
  allow_negative_rates: false
  max_absolute_diff: 300
  strict_confidence_check: true
  per_digit_confidence_threshold: 0.95
  high_confidence_threshold: 0.95
  max_consecutive_rejections: 10
  small_negative_tolerance: 5
  persist_state: true
  # Optional diagnostic sensors
  rejection_count_sensor:
    name: "Validator Rejection Count"
  raw_reading_sensor:
    name: "Validator Raw Reading"
  validator_state_sensor:
    name: "Validator State"

meter_reader_tflite:
  validator: water_validator
  # ... other config
```

### SSOCR Reader (Optional Validator)
The validator is optional provided the component supports it (e.g., `ssocr_reader_runner` (or the legacy readers)).

```yaml
ssocr_reader_runner:
  # validator: my_validator # Optional: Comment out if not needed
  # ... other config
```

### Multiple Instance Example
```yaml
value_validator:
  - id: digital_validator
    strict_confidence_check: true
  - id: analog_validator
    allow_negative_rates: true

meter_reader_tflite:
  validator: digital_validator
  # ...

analog_gauge_reader_legacy:
  validator: analog_validator
  # ...
```

## How a Reading Is Judged

The validator publishes a value exactly as it was read, or rejects the frame. It never combines digits from several frames.

1. **Confidence**: a digit that differs from the last accepted value needs `per_digit_confidence_threshold`.
2. **Limits**: a change within `max_absolute_diff` (and `max_flow_rate`, if set) is accepted at once. With `allow_negative_rates: false`, a decrease may not exceed `small_negative_tolerance`.
3. **Confirmation**: a value outside the limits, higher or lower, is accepted only after `max_consecutive_rejections` frames that agree with each other, span at least `confirmation_time`, and have every digit at `high_confidence_threshold` or above. Low-confidence frames neither count nor reset the count; a frame within the limits or a disagreeing confident frame does.

A misread that stays identical and confident for the whole confirmation period, such as constant glare, is still accepted. The same rule brings the value back once the camera reads correctly.

## Diagnostic Sensors

Optional sensors that expose the validator's internal state to Home Assistant:

- **rejection_count_sensor**: Current count of consecutive rejected readings (0 during normal operation)
- **raw_reading_sensor**: The value as read, before any validation or dial correction
- **validator_state_sensor**: Text state — one of `initializing`, `normal`, `rejecting`, `stuck`
- **validated_value_sensor**: The validated float reading (with dial fraction when analog_gauge_reader_legacy is active). **Only published on accepted readings** — if the reading is rejected, this sensor's value does not change. This allows comparing the raw `value_sensor` (always updated) against the validated value to debug validation issues.

These enable HA automations (e.g., notify when rejection count exceeds a threshold) and make debugging stuck episodes possible without reading ESP logs.

### Publishing Behavior

When the value_validator is configured together with `meter_reader_tflite`:

| Scenario | `value_sensor` (meter_reader) | `validated_value_sensor` (validator) |
|----------|-------------------------------|---------------------------------------|
| **No validator** | Published on valid + high confidence only | N/A |
| **Validator + accepted** | Published | Published (validated float) |
| **Validator + rejected** | Not published | Not published |

## Persistent State

- **persist_state** *(default: false)*: When enabled, saves `last_valid_reading` to flash across reboots. Prevents the validator from starting fresh after power cycles, avoiding the risk of accepting a bad first reading.

## Integration Examples

### Meter Reader TFLite
```yaml
value_validator:
  id: water_validator
  allow_negative_rates: false
  max_absolute_diff: 300
  strict_confidence_check: true
  per_digit_confidence_threshold: 0.95
  high_confidence_threshold: 0.95
  max_consecutive_rejections: 10
  small_negative_tolerance: 5
  persist_state: true
  # Optional diagnostic sensors
  rejection_count_sensor:
    name: "Validator Rejection Count"
  raw_reading_sensor:
    name: "Validator Raw Reading"
  validator_state_sensor:
    name: "Validator State"

meter_reader_tflite:
  validator: water_validator
  # ... other config
```

### SSOCR Reader (Optional Validator)
The validator is optional provided the component supports it (e.g., `ssocr_reader_runner` (or the legacy readers)).

```yaml
ssocr_reader_runner:
  # validator: my_validator # Optional: Comment out if not needed
  # ... other config
```

### Multiple Instance Example
```yaml
value_validator:
  - id: digital_validator
    strict_confidence_check: true
  - id: analog_validator
    allow_negative_rates: true

meter_reader_tflite:
  validator: digital_validator
  # ...

analog_gauge_reader_legacy:
  validator: analog_validator
  # ...
```

## How a Reading Is Judged

The validator publishes a value exactly as it was read, or rejects the frame. It never combines digits from several frames.

1. **Confidence**: a digit that differs from the last accepted value needs `per_digit_confidence_threshold`.
2. **Limits**: a change within `max_absolute_diff` (and `max_flow_rate`, if set) is accepted at once. With `allow_negative_rates: false`, a decrease may not exceed `small_negative_tolerance`.
3. **Confirmation**: a value outside the limits, higher or lower, is accepted only after `max_consecutive_rejections` frames that agree with each other, span at least `confirmation_time`, and have every digit at `high_confidence_threshold` or above. Low-confidence frames neither count nor reset the count; a frame within the limits or a disagreeing confident frame does.

A misread that stays identical and confident for the whole confirmation period, such as constant glare, is still accepted. The same rule brings the value back once the camera reads correctly.

## Diagnostic Sensors

Optional sensors that expose the validator's internal state to Home Assistant:

- **rejection_count_sensor**: Current count of consecutive rejected readings (0 during normal operation)
- **raw_reading_sensor**: The value as read, before any validation or dial correction
- **validator_state_sensor**: Text state — one of `initializing`, `normal`, `rejecting`, `stuck`
- **validated_value_sensor**: The validated float reading (with dial fraction when analog_gauge_reader_legacy is active). **Only published on accepted readings** — if the reading is rejected, this sensor's value does not change. This allows comparing the raw `value_sensor` (always updated) against the validated value to debug validation issues.

These enable HA automations (e.g., notify when rejection count exceeds a threshold) and make debugging stuck episodes possible without reading ESP logs.

### Publishing Behavior

When the value_validator is configured together with `meter_reader_tflite`:

| Scenario | `value_sensor` (meter_reader) | `validated_value_sensor` (validator) |
|----------|-------------------------------|---------------------------------------|
| **No validator** | Published on valid + high confidence only | N/A |
| **Validator + valid** | Published always (raw digits) | Published (validated float) |
| **Validator + rejected** | Published always (raw digits) | **Frozen** (last valid value) |

This makes it easy to spot when the validator is filtering readings: the raw sensor shows every attempt, while the validated sensor only updates on accepted values.

## Persistent State

When `persist_state: true`, the last valid reading is saved to flash memory. After a reboot, the validator resumes from the saved value instead of waiting for a new first reading. This prevents the risk of blindly accepting a bad first reading after power cycles.

- Manually set values (`set_last_valid_reading`, e.g. from Home Assistant) are persisted immediately.
- Changed readings are committed right away with `global_preferences->sync()` instead of waiting for `flash_write_interval`, so a reboot cannot restore an older value. Writes only happen when the value actually changes.
- After a restore, `max_flow_rate` counts from boot. Consumption during a long power cut therefore goes through confirmation.
- `0` is a valid saved reading (for example a brand-new meter) and is restored normally.

## Dial-Aware Correction (Analog Gauge Reader Integration)

When used together with the `analog_gauge_reader_legacy` component, the value_validator can correct digit boundary transitions using the analog dial fraction. This solves the problem where TFLite digit recognition may misread a digit that is physically transitioning between two values on the meter.

### How It Works

1. **analog_gauge_reader_legacy** reads multiple dials (e.g. scale=1.0, scale=0.1, scale=0.01) and sums them: `summed_dial_value = Σ(dial_val[i] × scale[i])`
2. The **fractional part** of the summed value (`fmodf(summed_dial_value, 1.0)`) is fed to the validator
3. **meter_reader_tflite** reads the digit wheels and calls `validate_reading()` with the float overload
4. The validator applies correction:
   - **If fraction > high_threshold (default 0.80)**: The digit wheel is about to turn → subtract 1 from the integer (e.g. 210600 → 210599)
   - **If fraction < low_threshold (default 0.20)**: The digit wheel is solid → keep the integer as-is
   - **Middle zone (0.20–0.80)**: No correction, rely on confidence-based validation
5. **Final output** = `corrected_integer + dial_fraction` (e.g. `210599.847`)

### Configuration

```yaml
value_validator:
  id: combined_validator
  enable_dial_correction: true           # Enable correction (default: true)
  dial_correction_high_threshold: 0.80   # Above this → subtract 1 (default: 0.80)
  dial_correction_low_threshold: 0.20    # Below this → keep as-is (default: 0.20)

meter_reader_tflite:
  validator: combined_validator
  # ... digit zones ...

analog_gauge_reader_legacy:
  validator: combined_validator          # Same validator instance!
  dials:
    - id: dial_1
      scale: 1.0                         # Units digit
    - id: dial_2
      scale: 0.1                         # Tenths digit
    - id: dial_3
      scale: 0.01                        # Hundredths digit
```

> **Important**: Both `meter_reader_tflite` and `analog_gauge_reader_legacy` must reference the **same** `value_validator` instance. The analog_gauge_reader_legacy feeds the dial fraction, and the meter_reader_tflite reads digits — the validator combines both into a single validated float.

### Guard Macros

All dial-aware correction logic is guarded by `#if defined(USE_ANALOG_GAUGE_READER) || defined(USE_ANALOG_GAUGE_READER_RUNNER)`. When neither reader is included in the project, the validator behaves exactly as before (integer output only). No code size or performance impact.

## Runtime Control

Validation parameters can be adjusted at runtime using Home Assistant services or the provided switches/numbers in component YAML packages.
**Note**: The controls package (`value_validator_controls.yaml`) currently defaults to controlling the validator with ID `${id_prefix}_validator`.

## Tests

Host tests, needing only a C++20 compiler:

```bash
python tests/components/value_validator/host/run_tests.py
```
