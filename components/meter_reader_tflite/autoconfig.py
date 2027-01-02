"""The ``autoconfig:`` block of meter_reader_tflite: finds a mechanical counter and each of its wheels.

Three models of the meternet project, downloaded only for a search, find the counter in the
whole camera frame, tell whether it is upside down, and find each wheel in the camera window
around it. The window, the rotation and one crop zone per wheel are kept over a restart.

The search for the counter is that of meter_window_finder, whose counter_finder.h it uses.

With server_url, a server does the search instead (tools/autoconfig_server): the device sends it
one whole frame and applies the answer. The models and their code are then left out.

Imported only when the block is there, so that a reader without it loads none of this.
"""

import esphome.codegen as cg
from esphome.components import esp32, esp32_camera, text_sensor
from esphome.components.meter_window_finder import WINDOW_FRAME_SIZES
from esphome.components.meter_window_reader import frame_size
from esphome.components.tflite_http_runtime import TFLiteHttpRuntime
from esphome.components.tflite_model_io.model_reader import read_model_io
from esphome.components.tflite_model_source import resolve_model_source
from esphome.components.tflite_model_source.model_source import TYPE_HTTP
import esphome.config_validation as cv
from esphome.const import (
    CONF_FILE,
    CONF_HEIGHT,
    CONF_ID,
    CONF_MODEL,
    CONF_PATH,
    CONF_RESOLUTION,
    CONF_STATUS,
    CONF_TYPE,
    CONF_URL,
    CONF_WIDTH,
    ENTITY_CATEGORY_DIAGNOSTIC,
    TYPE_LOCAL,
)
import esphome.final_validate as fv
from esphome.types import ConfigType

CONF_CAMERA_ID = "camera_id"
CONF_FINDER_MODEL_ID = "finder_model_id"
CONF_UPDOWN_MODEL_ID = "updown_model_id"
CONF_DIGITBOX_MODEL_ID = "digitbox_model_id"
CONF_FLASH_LIGHT_CONTROLLER = "flash_light_controller"
CONF_SERVER_URL = "server_url"
CONF_API_KEY = "api_key"

# Shapes of the inputs and of the outputs, as counter_finder.h and digit_boxes.h read them.
MODEL_SHAPES = {
    CONF_FINDER_MODEL_ID: ((1, 256, 256, 3), {(1, 128, 128, 1), (1, 64, 64, 6)}),
    CONF_UPDOWN_MODEL_ID: ((1, 48, 320, 3), {(1, 1)}),
    CONF_DIGITBOX_MODEL_ID: ((1, 416, 416, 3), {(1, 104, 104, 1), (1, 104, 104, 6)}),
}

meter_reader_tflite_autoconfig_ns = cg.esphome_ns.namespace(
    "meter_reader_tflite_autoconfig"
)
MeterReaderTFLiteAutoconfig = meter_reader_tflite_autoconfig_ns.class_(
    "MeterReaderTFLiteAutoconfig", cg.Component
)


def auto_load(config: ConfigType) -> list[str]:
    """What the block needs, on top of the reader's own components."""
    # meter_window_finder and meter_window_reader only lend their headers counter_finder.h and
    # window_cut.h; neither needs an entry of its own.
    load = ["meter_window_finder", "meter_window_reader", "text_sensor"]
    # The server's answer is JSON.
    return load + ["json"] if CONF_SERVER_URL in config else load


def _validate_mode(config: ConfigType) -> ConfigType:
    """The search runs either on a server, or on the device with its three models."""
    if CONF_SERVER_URL in config:
        if extra := [key for key in MODEL_SHAPES if key in config]:
            raise cv.Invalid("The server has its own models", path=[extra[0]])
        if CONF_API_KEY not in config:
            raise cv.Invalid(f"{CONF_SERVER_URL} needs {CONF_API_KEY}")
        return config
    if CONF_API_KEY in config:
        raise cv.Invalid(f"{CONF_API_KEY} is only used with {CONF_SERVER_URL}")
    if missing := [key for key in MODEL_SHAPES if key not in config]:
        raise cv.Invalid(f"Give {CONF_SERVER_URL}, or the models: {', '.join(missing)}")
    # The digit-box model needs about 5.5 MB of PSRAM; a classic ESP32 reaches only 4 MB. The size of a board's
    # PSRAM is not in the configuration, so the component checks it at boot.
    esp32.only_on_variant(
        supported=[esp32.VARIANT_ESP32S3],
        msg_prefix="autoconfig without server_url needs an ESP32-S3 with 8 MB of PSRAM: it",
    )(config)
    return config


SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(MeterReaderTFLiteAutoconfig),
            cv.Optional(CONF_FINDER_MODEL_ID): cv.use_id(TFLiteHttpRuntime),
            cv.Optional(CONF_UPDOWN_MODEL_ID): cv.use_id(TFLiteHttpRuntime),
            cv.Optional(CONF_DIGITBOX_MODEL_ID): cv.use_id(TFLiteHttpRuntime),
            # The server's address, e.g. http://192.168.1.10:5124
            cv.Optional(CONF_SERVER_URL): cv.url,
            cv.Optional(CONF_API_KEY): cv.string_strict,
            # The last search's result, or why it failed.
            cv.Optional(CONF_STATUS): text_sensor.text_sensor_schema(
                icon="mdi:image-search",
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _validate_mode,
)


def _check_model(config: ConfigType, key: str) -> None:
    """Check that a model has the shapes and the type the component reads."""
    model = fv.get_declaring_config(config[key])
    if (file := model.get(CONF_FILE)) is not None:
        source = {CONF_TYPE: TYPE_LOCAL, CONF_PATH: file}
    else:
        source = {CONF_TYPE: TYPE_HTTP, CONF_URL: model[CONF_URL]}
    model_path, _ = resolve_model_source({CONF_MODEL: source})
    model_io = read_model_io(model_path)
    input_shape, output_shapes = MODEL_SHAPES[key]
    if (
        len(model_io.inputs) != 1
        or model_io.inputs[0].type != "uint8"
        or tuple(model_io.inputs[0].shape) != input_shape
        or any(output.type != "uint8" for output in model_io.outputs)
        or {tuple(output.shape) for output in model_io.outputs} != output_shapes
    ):
        raise cv.Invalid(
            f"This is not a meternet model for {key}: it needs one uint8 input {input_shape} "
            f"and the uint8 outputs {sorted(output_shapes)}",
            path=[key],
        )


def final_validate(config: ConfigType, reader: ConfigType) -> None:
    """Check the block of a reader: its camera, the components around it, and the models."""
    full_config = fv.full_config.get()
    if full_config.get("meter_window_finder"):
        raise cv.Invalid(
            "One camera has one window: use autoconfig or meter_window_finder"
        )
    for component in ("network", "psram"):
        if component not in full_config:
            raise cv.Invalid(f"autoconfig needs the {component} component")
    if CONF_CAMERA_ID not in reader:
        raise cv.Invalid(f"autoconfig needs the reader's {CONF_CAMERA_ID}")
    camera_config = fv.get_declaring_config(reader[CONF_CAMERA_ID])
    if esp32_camera.CONF_WINDOW in camera_config:
        raise cv.Invalid(
            "autoconfig sets the camera's window; remove window: from the esp32_camera",
            path=[CONF_CAMERA_ID],
        )
    if CONF_SERVER_URL not in config:
        for key in MODEL_SHAPES:
            _check_model(config, key)
    width, height = frame_size(str(camera_config[CONF_RESOLUTION]))
    if (width, height) not in WINDOW_FRAME_SIZES:
        sizes = " or ".join(f"{w}x{h}" for w, h in WINDOW_FRAME_SIZES)
        raise cv.Invalid(
            f"autoconfig needs the camera resolution {sizes}, not {width}x{height}",
            path=[CONF_CAMERA_ID],
        )
    config[CONF_WIDTH], config[CONF_HEIGHT] = width, height


async def to_code(config: ConfigType, reader: ConfigType, reader_var: cg.MockObj) -> None:
    """Create the autoconfig of a reader."""
    cg.add_define("USE_METER_READER_TFLITE_AUTOCONFIG")
    # Compiles set_window() and reset_window() of the camera.
    cg.add_define("USE_ESP32_CAMERA_WINDOW")
    # The wheels of a counter are rarely level with the camera.
    cg.add_define("USE_CAMERA_ROTATOR")
    var = cg.new_Pvariable(config[CONF_ID], config[CONF_WIDTH], config[CONF_HEIGHT])
    await cg.register_component(var, config)
    cg.add(var.set_camera(await cg.get_variable(reader[CONF_CAMERA_ID])))
    cg.add(var.set_reader(reader_var))
    if CONF_SERVER_URL in config:
        cg.add_define("USE_METER_READER_TFLITE_AUTOCONFIG_SERVER")
        esp32.include_builtin_idf_component("esp_http_client")
        # For an https address.
        esp32.add_idf_sdkconfig_option("CONFIG_MBEDTLS_CERTIFICATE_BUNDLE", True)
        url = config[CONF_SERVER_URL].rstrip("/") + "/api/autoconfig"
        cg.add(var.set_server(url, config[CONF_API_KEY]))
    else:
        cg.add(
            var.set_finder_model(await cg.get_variable(config[CONF_FINDER_MODEL_ID]))
        )
        cg.add(
            var.set_direction_model(await cg.get_variable(config[CONF_UPDOWN_MODEL_ID]))
        )
        cg.add(
            var.set_digit_model(await cg.get_variable(config[CONF_DIGITBOX_MODEL_ID]))
        )
    if CONF_FLASH_LIGHT_CONTROLLER in reader:
        cg.add_define("USE_METER_READER_TFLITE_AUTOCONFIG_FLASH")
        flash = await cg.get_variable(reader[CONF_FLASH_LIGHT_CONTROLLER])
        cg.add(var.set_flash_light_controller(flash))
    if CONF_STATUS in config:
        cg.add(
            var.set_status_text_sensor(
                await text_sensor.new_text_sensor(config[CONF_STATUS])
            )
        )
