# tflite_http_runtime

Runs a model that is not stored in the firmware. On each run the device downloads it over
HTTP(S) into PSRAM, runs it, and frees the model and its tensor arena again. Use it for a
model that is needed only now and then, or that does not fit in the flash.

Submitted to ESPHome as [esphome#24957](https://github.com/esphome/esphome/pull/24957). The full
documentation, with a component that uses `ModelListener` and a water meter read from
automations, is in [esphome.io#8628](https://github.com/esphome/esphome.io/pull/8628).

## Requirements

- ESPHome 2026.12.0 or newer.
- An ESP32 with `psram:`. Each run needs free PSRAM for the model plus its tensor arena.
- `http_request:`.
- `arena_location: internal` must not be set on `tflite_memory_handler`.

## Configuration

```yaml
http_request:

tflite_http_runtime:
  - id: my_model
    url: https://github.com/nliaudat/esphome_ai_component/blob/main/samples/models/anomalynet_fp32.tflite
    file: samples/models/anomalynet_fp32.tflite
    on_result:
      - lambda: |-
          const float *logits = reinterpret_cast<const float *>(id(my_model).output_tensor(0)->data.raw);
          ESP_LOGI("model", "normal %.3f, anomaly %.3f", logits[0], logits[1]);
```

| Option | Description |
|---|---|
| `url` | **Required.** Where the device gets the model: `http://` or `https://`, with a path ending in `.tflite`. A `github.com/.../blob/...` link is turned into the link of the file itself. |
| `file` | The same file on the build machine. Without it, the build downloads the model from `url`. |
| `http_request_id` | The `http_request` component to download with. Needed only if there are several. |
| `tensor_arena_size` | Where the device starts measuring the arena, 8 KB to 32 MB. Estimated from the model by default; set it when the build says it cannot. |
| `on_result` | Actions run after an inference, while the outputs can still be read. Actions that wait (`delay`, ...) are not allowed. |

Several entries can be declared, one per model.

## `tflite_http_runtime.run`

```yaml
button:
  - platform: template
    name: Run Downloaded Model
    on_press:
      - tflite_http_runtime.run:
          id: my_model
          data: |-
            static const float WINDOW[32] = {};
            return {reinterpret_cast<const uint8_t *>(WINDOW), sizeof(WINDOW)};
          on_error:
            - logger.log: "Model run failed"
```

| Option | Description |
|---|---|
| `id` | **Required.** The model to run. |
| `data` | **Required.** A lambda returning the input bytes. It is called once the model is loaded, and the bytes must stay valid until the run ends, so do not return a local array. |
| `on_error` | Actions run when the run fails. Actions that wait are not allowed. |

- The download and the inference run on their own task, so the main loop keeps running.
- The actions after `run` start when the model has been freed, **also after a failed run**
  (after `on_error`).
- One run at a time per model: a `run` while one is in progress fails.

## The build and the server must agree

The build records the CRC32 of the model and builds in the operators it uses. The device
refuses a download whose CRC32 differs, so **after changing the file on the server, rebuild
and flash**.

The server must answer with status 200 and a `Content-Length` header.

## A run fails

The log gives the reason.

| Log message | Check |
|---|---|
| `Could not download` | Network, URL, certificate, and the `timeout` of `http_request`. |
| `The server answered with status ...` | The URL. |
| `The server did not send a Content-Length` | The server sends the file chunked; serve it from another one. |
| `Failed to allocate ... bytes of PSRAM for the model` | Free PSRAM. |
| `Model CRC32 verification failed` | The file on the server is not the one the firmware was built with. |
| `A run is already in progress` | Wait for the previous run to end. |

## From C++

A component can run the model itself by implementing `ModelListener` and calling
`run(listener)`, which also allows several inputs per download. See
[`tflite_http_runtime.h`](tflite_http_runtime.h), and
[`meter_window_finder`](../meter_window_finder/README.md) for a user of it.

## Sample

[config_sample_http_model.yaml](../../config_sample_http_model.yaml)
