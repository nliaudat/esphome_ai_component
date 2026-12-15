# tflite_forecast

Predicts how warm a floor heated room will be in 1, 3, 6, 12, 24 and 48 hours, with the
forecast model of [tiny-thermal-model](https://github.com/nliaudat/tiny-thermal-model). It
records the room temperature, the thermostat target, the outdoor temperature and the solar
radiation, and publishes a forecast every 15 minutes. **It controls nothing**: it takes no
valve input, and heating control and safety limits stay outside.

## Configuration

```yaml
tflite_forecast:
  - id: dining_forecast
    model: github://nliaudat/tiny-thermal-model/model/output/forecast.tflite
    room: dining_temperature
    target: dining_target
    outdoor: outdoor_temperature
    solar: solar_radiation
    time_id: ha_time
    history_hours:
      name: "Dining forecast history"
    outputs:
      - hours: 1
        name: "Dining in 1 h"
      - hours: 6
        name: "Dining in 6 h"
        value: change
```

A complete example is [config_sample_forecast.yaml](../../config_sample_forecast.yaml).

| Option | Description |
|---|---|
| `model` | **Required.** The forecast model, float32 `[1, 30]` in and `[1, 6]` out: a local file, `github://` or `http(s)://`. |
| `room`, `target`, `outdoor` | **Required.** Sensors in °C. |
| `solar` | **Required.** Sensor of the solar radiation in W/m². |
| `time_id` | **Required.** A time source. Use local time: the model was trained on `Europe/Zurich`. |
| `outputs` | **Required.** One sensor per forecast. |
| `outputs[].hours` | **Required.** 1, 3, 6, 12, 24 or 48. |
| `outputs[].value` | `temperature` (default), the room temperature expected then, or `change`, the difference from now. |
| `history_hours` | Sensor of the hours recorded, 0 to 48. |
| `require_api_connection` | `true` records nothing while Home Assistant is not connected. |
| `tensor_arena_size`, `compressed`, `debug` | As for the other TFLite components. |

Use one entry per room.

## When there is no forecast

- **The first one comes after 48 hours.** The history is kept in memory, so a restart or an
  update starts it again.
- While a signal is missing, or the time is not set.
- While a lost quarter hour sits 1, 3, 6, 12, 24 or 48 hours back, or a window has less
  than 80 % of its readings.

A forecast already published then becomes unknown, so an old value does not pass for a
present one. The log says why at `DEBUG` level.

`homeassistant` sensors keep their last value while Home Assistant is away, and that value
would be recorded as a reading. Set `require_api_connection: true` when the signals come
from Home Assistant.

## Accuracy

The model learned from four rooms of one house. There, its error is about 9 % below that
of assuming no change. On a room it never saw, such a model was **worse** than assuming no
change. Record the forecasts and compare them with what happens before relying on them.
The details are in the
[model specification](https://github.com/nliaudat/tiny-thermal-model/blob/main/docs/forecast-model-spec.md).

## Test

```bash
python tests/components/tflite_forecast/test_forecast_history.py
```

It needs `g++`, and checks the history rules, the inputs of a constant history and the
model's outputs against the published values.
