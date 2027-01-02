"""Reads a mechanical counter from the frames of an esp32_camera.

The model reads the whole counter at once (see tflite_meter_window), so one crop zone
around all of its wheels is needed. A frame is decoded by camera_decoder, turned and cut
as the model's training windows were, and read on a task of its own.
"""

import esphome.codegen as cg
from esphome.components import (
    camera_decoder,
    data_collector,
    esp32_camera,
    flash_light_controller,
    globals as globals_component,
    sensor,
    text_sensor,
    value_validator,
)
from esphome.components.camera_decoder import ESP32CameraJPEGDecoder
from esphome.components.tflite_image import CONF_FRAME_HEIGHT, CONF_FRAME_WIDTH
from esphome.components.tflite_meter_window import (
    METER_WINDOW_SCHEMA,
    configure as configure_window,
    final_validate_window,
)
from esphome.components.tflite_micro_runtime import PER_MODEL_SCHEMA, declare_model
from esphome.components.tflite_model_io.model_reader import read_model_io
from esphome.components.tflite_output_processor import CONF_DECODER_ID
import esphome.config_validation as cv
from esphome.const import (
    CONF_HEIGHT,
    CONF_ID,
    CONF_RESOLUTION,
    CONF_ROTATION,
    CONF_TYPE,
    CONF_UPDATE_INTERVAL,
    CONF_VALUE,
    CONF_WIDTH,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_PERCENT,
)
import esphome.final_validate as fv
from esphome.types import ConfigType

CODEOWNERS = ["@nliaudat"]
DOMAIN = "meter_window_reader"

# esp32_camera_utils parses the crop zones.
AUTO_LOAD = [
    "camera",
    "camera_decoder",
    "esp32_camera_utils",
    "sensor",
    "text_sensor",
    "tflite_image",
    "tflite_meter_window",
    "tflite_micro_runtime",
]
DEPENDENCIES = ["esp32_camera", "psram"]
MULTI_CONF = True
# the autoconfig of meter_reader_tflite auto-loads this component for window_cut.h, without an entry.
MULTI_CONF_NO_DEFAULT = True

CONF_CAMERA_ID = "camera_id"
CONF_CONFIDENCE = "confidence"
CONF_CROP_ZONES_GLOBAL = "crop_zones_global"
CONF_DATA_COLLECTOR = "data_collector"
CONF_FLASH_LIGHT_CONTROLLER = "flash_light_controller"
CONF_JPEG_DECODER_ID = "jpeg_decoder_id"
CONF_READER_ID = "reader_id"
CONF_READING = "reading"
CONF_VALIDATOR = "validator"
CONF_WINDOW_DUMP = "window_dump"

meter_window_reader_ns = cg.esphome_ns.namespace("meter_window_reader")
MeterWindowReader = meter_window_reader_ns.class_(
    "MeterWindowReader", cg.PollingComponent
)

# The window always has the size of the model's input, so there is no frame to scale.
WINDOW_SCHEMA = cv.Schema(
    {
        key: value
        for key, value in METER_WINDOW_SCHEMA.schema.items()
        if key not in (CONF_FRAME_WIDTH, CONF_FRAME_HEIGHT)
    }
)

CONFIG_SCHEMA = cv.All(
    PER_MODEL_SCHEMA.extend(WINDOW_SCHEMA)
    .extend(cv.polling_component_schema("60s"))
    .extend(
        {
            cv.GenerateID(CONF_READER_ID): cv.declare_id(MeterWindowReader),
            cv.GenerateID(CONF_JPEG_DECODER_ID): cv.declare_id(ESP32CameraJPEGDecoder),
            cv.Required(CONF_CAMERA_ID): cv.use_id(esp32_camera.ESP32Camera),
            # A string global with one zone, [[x1,y1,x2,y2]], in the rotated frame.
            cv.Required(CONF_CROP_ZONES_GLOBAL): cv.use_id(
                globals_component.GlobalsComponent
            ),
            # Clockwise degrees that make the counter level.
            cv.Optional(CONF_ROTATION, default=0): cv.float_range(min=-360, max=360),
            cv.Optional(CONF_VALUE): sensor.sensor_schema(accuracy_decimals=0),
            cv.Optional(CONF_CONFIDENCE): sensor.sensor_schema(
                unit_of_measurement=UNIT_PERCENT,
                accuracy_decimals=1,
                icon="mdi:percent",
                state_class=STATE_CLASS_MEASUREMENT,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            # Every reading as it was read, with its leading zeros.
            cv.Optional(CONF_READING): text_sensor.text_sensor_schema(
                icon="mdi:counter",
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_VALIDATOR): cv.use_id(value_validator.ValueValidator),
            cv.Optional(CONF_FLASH_LIGHT_CONTROLLER): cv.use_id(
                flash_light_controller.FlashLightController
            ),
            # Gets the frame of each reading whose confidence is below the threshold.
            cv.Optional(CONF_DATA_COLLECTOR): cv.use_id(data_collector.DataCollector),
            # Adds request_dump(), which logs a reading's frame and window.
            cv.Optional(CONF_WINDOW_DUMP, default=False): cv.boolean,
        }
    ),
    cv.only_on_esp32,
)


def frame_size(resolution: str) -> tuple[int, int]:
    """Width and height of an esp32_camera resolution, also for a name like VGA."""
    size = str(esp32_camera.FRAME_SIZES[resolution.upper()])
    for name, value in esp32_camera.FRAME_SIZES.items():
        if str(value) == size and "X" in name:
            width, height = name.split("X")
            return int(width), int(height)
    raise cv.Invalid(f"Unknown camera resolution {resolution}")


def _final_validate(config: ConfigType) -> None:
    """Check the model, the camera's format and the type of the crop zone global."""
    final_validate_window(config)
    camera_config = fv.get_declaring_config(config[CONF_CAMERA_ID])
    if (
        camera_config[esp32_camera.CONF_PIXEL_FORMAT] != "JPEG"
        and camera_config.get(esp32_camera.CONF_JPEG_QUALITY, 0) == 0
    ):
        raise cv.Invalid(
            "meter_window_reader needs JPEG frames; set pixel_format: JPEG, or a "
            "jpeg_quality other than 0, on the esp32_camera",
            path=[CONF_CAMERA_ID],
        )
    zones = fv.get_declaring_config(config[CONF_CROP_ZONES_GLOBAL])
    if zones[CONF_TYPE] != "std::string":
        raise cv.Invalid(
            f"The global has the type {zones[CONF_TYPE]}; the crop zones need "
            f"std::string",
            path=[CONF_CROP_ZONES_GLOBAL],
        )
    finders = fv.full_config.get().get("meter_window_finder") or []
    if any(finder[CONF_READER_ID] == config[CONF_READER_ID] for finder in finders):
        # The finder sets the camera's window at run time, so the decoder allocates its
        # buffer for the first frame; one for the whole frame could be several MB.
        return
    if (camera_window := camera_config.get(esp32_camera.CONF_WINDOW)) is not None:
        # The camera delivers its sensor window, not the whole resolution.
        width, height = camera_window[CONF_WIDTH], camera_window[CONF_HEIGHT]
    else:
        width, height = frame_size(str(camera_config[CONF_RESOLUTION]))
    # Read back by to_code, to size the decoder's buffer at boot.
    config[CONF_WIDTH], config[CONF_HEIGHT] = width, height


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config: ConfigType) -> None:
    """Create the runtime and its decoder, the frame decoder, then the reader."""
    # The interval is the reader's; the runtime is not a polling component.
    runtime, model_path = await declare_model(
        {key: value for key, value in config.items() if key != CONF_UPDATE_INTERVAL}
    )
    await configure_window(runtime, config, model_path)
    window = await cg.get_variable(config[CONF_DECODER_ID])

    # The reader turns the frame itself, by any angle, while it cuts the window.
    await camera_decoder.to_code(
        {
            CONF_ID: config[CONF_JPEG_DECODER_ID],
            camera_decoder.CONF_OUTPUT_TYPE: cv.enum(
                camera_decoder.OUTPUT_TYPES, upper=True
            )("RGB888"),
            CONF_ROTATION: 0,
            **{key: config[key] for key in (CONF_WIDTH, CONF_HEIGHT) if key in config},
        }
    )

    _, height, width, _ = read_model_io(model_path).inputs[0].shape
    var = cg.new_Pvariable(config[CONF_READER_ID], runtime, window, width, height)
    await cg.register_component(
        var, {CONF_UPDATE_INTERVAL: config[CONF_UPDATE_INTERVAL]}
    )
    cg.add(var.set_decoder(await cg.get_variable(config[CONF_JPEG_DECODER_ID])))
    cg.add(var.set_camera(await cg.get_variable(config[CONF_CAMERA_ID])))
    cg.add(var.set_rotation(config[CONF_ROTATION]))
    zones = await cg.get_variable(config[CONF_CROP_ZONES_GLOBAL])
    cg.add(var.set_crop_zones(zones.value()))

    if CONF_VALUE in config:
        cg.add(var.set_value_sensor(await sensor.new_sensor(config[CONF_VALUE])))
    if CONF_CONFIDENCE in config:
        cg.add(
            var.set_confidence_sensor(await sensor.new_sensor(config[CONF_CONFIDENCE]))
        )
    if CONF_READING in config:
        cg.add(
            var.set_reading_text_sensor(
                await text_sensor.new_text_sensor(config[CONF_READING])
            )
        )
    if CONF_VALIDATOR in config:
        cg.add_define("USE_METER_WINDOW_READER_VALIDATOR")
        cg.add(var.set_validator(await cg.get_variable(config[CONF_VALIDATOR])))
    if CONF_FLASH_LIGHT_CONTROLLER in config:
        cg.add_define("USE_METER_WINDOW_READER_FLASH")
        flash = await cg.get_variable(config[CONF_FLASH_LIGHT_CONTROLLER])
        cg.add(var.set_flash_light_controller(flash))
    if CONF_DATA_COLLECTOR in config:
        cg.add_define("USE_METER_WINDOW_READER_DATA_COLLECTOR")
        collector = await cg.get_variable(config[CONF_DATA_COLLECTOR])
        cg.add(var.set_data_collector(collector))
    if config[CONF_WINDOW_DUMP]:
        cg.add_define("USE_METER_WINDOW_READER_DUMP")
