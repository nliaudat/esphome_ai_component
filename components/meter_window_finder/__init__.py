"""Finds a mechanical counter in the whole camera frame and sets up a meter_window_reader.

Two models of the meternet project, downloaded only for a search, find the counter and
tell whether it is upside down. The camera's window, the crop zone and the rotation
follow from that, and are kept over a restart.
"""

import esphome.codegen as cg
from esphome.components import esp32_camera, flash_light_controller, text_sensor
from esphome.components.meter_window_reader import (
    CONF_CAMERA_ID,
    CONF_FLASH_LIGHT_CONTROLLER,
    CONF_READER_ID,
    MeterWindowReader,
    frame_size,
)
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

CODEOWNERS = ["@nliaudat"]
DOMAIN = "meter_window_finder"

AUTO_LOAD = ["text_sensor"]
DEPENDENCIES = [
    "esp32_camera",
    "meter_window_reader",
    "network",
    "psram",
]
# tflite_http_runtime is not listed: the model ids below require it, and the autoconfig of meter_reader_tflite auto-loads
# this component, without an entry, also when a server does its search and no model runs on the device.
# The reader looks for the finder that sets it up, in a list; one camera has one window.
MULTI_CONF = True
# the autoconfig of meter_reader_tflite auto-loads this component for counter_finder.h, without an entry.
MULTI_CONF_NO_DEFAULT = True

CONF_FINDER_MODEL_ID = "finder_model_id"
CONF_UPDOWN_MODEL_ID = "updown_model_id"

# Shapes of the inputs and of the outputs, as counter_finder.h reads them.
MODEL_SHAPES = {
    CONF_FINDER_MODEL_ID: ((1, 256, 256, 3), {(1, 128, 128, 1), (1, 64, 64, 6)}),
    CONF_UPDOWN_MODEL_ID: ((1, 48, 320, 3), {(1, 1)}),
}

meter_window_finder_ns = cg.esphome_ns.namespace("meter_window_finder")
MeterWindowFinder = meter_window_finder_ns.class_("MeterWindowFinder", cg.Component)

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(MeterWindowFinder),
            cv.GenerateID(CONF_CAMERA_ID): cv.use_id(esp32_camera.ESP32Camera),
            cv.GenerateID(CONF_READER_ID): cv.use_id(MeterWindowReader),
            cv.Required(CONF_FINDER_MODEL_ID): cv.use_id(TFLiteHttpRuntime),
            cv.Required(CONF_UPDOWN_MODEL_ID): cv.use_id(TFLiteHttpRuntime),
            cv.Optional(CONF_FLASH_LIGHT_CONTROLLER): cv.use_id(
                flash_light_controller.FlashLightController
            ),
            # The last search's result, or why it failed.
            cv.Optional(CONF_STATUS): text_sensor.text_sensor_schema(
                icon="mdi:image-search",
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    cv.only_on_esp32,
)


# The OV2640 reads these out pixel by pixel. At other sizes it scales a crop, whose steps of
# four sensor pixels would move the window against the zone.
WINDOW_FRAME_SIZES = ((1600, 1200), (800, 600))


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


def _final_validate(config: ConfigType) -> None:
    """Check the camera, that it is the reader's, and the models."""
    if len(fv.full_config.get()[DOMAIN]) > 1:
        raise cv.Invalid("Only one meter_window_finder is supported")
    camera_config = fv.get_declaring_config(config[CONF_CAMERA_ID])
    if esp32_camera.CONF_WINDOW in camera_config:
        raise cv.Invalid(
            "The finder sets the camera's window; remove window: from the esp32_camera",
            path=[CONF_CAMERA_ID],
        )
    reader = fv.get_declaring_config(config[CONF_READER_ID])
    if reader[CONF_CAMERA_ID] != config[CONF_CAMERA_ID]:
        raise cv.Invalid("The reader uses another camera", path=[CONF_READER_ID])
    for key in MODEL_SHAPES:
        _check_model(config, key)
    width, height = frame_size(str(camera_config[CONF_RESOLUTION]))
    if (width, height) not in WINDOW_FRAME_SIZES:
        sizes = " or ".join(f"{w}x{h}" for w, h in WINDOW_FRAME_SIZES)
        raise cv.Invalid(
            f"The finder needs the camera resolution {sizes}, not {width}x{height}",
            path=[CONF_CAMERA_ID],
        )
    config[CONF_WIDTH], config[CONF_HEIGHT] = width, height


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config: ConfigType) -> None:
    """Create the finder."""
    # Compiles set_window() and reset_window() of the camera.
    cg.add_define("USE_ESP32_CAMERA_WINDOW")
    var = cg.new_Pvariable(config[CONF_ID], config[CONF_WIDTH], config[CONF_HEIGHT])
    await cg.register_component(var, config)
    cg.add(var.set_camera(await cg.get_variable(config[CONF_CAMERA_ID])))
    cg.add(var.set_reader(await cg.get_variable(config[CONF_READER_ID])))
    cg.add(var.set_finder_model(await cg.get_variable(config[CONF_FINDER_MODEL_ID])))
    cg.add(var.set_direction_model(await cg.get_variable(config[CONF_UPDOWN_MODEL_ID])))
    if CONF_FLASH_LIGHT_CONTROLLER in config:
        cg.add_define("USE_METER_WINDOW_FINDER_FLASH")
        flash = await cg.get_variable(config[CONF_FLASH_LIGHT_CONTROLLER])
        cg.add(var.set_flash_light_controller(flash))
    if CONF_STATUS in config:
        cg.add(
            var.set_status_text_sensor(
                await text_sensor.new_text_sensor(config[CONF_STATUS])
            )
        )
