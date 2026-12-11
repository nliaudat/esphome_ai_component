import esphome.codegen as cg
from esphome.components import esp32_camera, sensor, text_sensor
import esphome.config_validation as cv

try:
    from esphome.components import value_validator
except ImportError:
    value_validator = None

from esphome.const import CONF_ID, CONF_NAME
from esphome.core import CORE

CONF_CAMERA_ID = "camera_id"

DEPENDENCIES = ["esp32_camera"]
# Same C++ namespace, class names and USE_ define as `ssocr_reader`, so the two
# cannot be compiled into one firmware.
CONFLICTS_WITH = ["ssocr_reader"]
# sensor: publishes value/confidence sensors via sensor.sensor_schema().
# light: flashlight_coordinator.h unconditionally includes light_state.h.
AUTO_LOAD = ["esp32_camera_utils", "sensor", "light"]

ssocr_reader_ns = cg.esphome_ns.namespace("ssocr_reader")
SSOCRReader = ssocr_reader_ns.class_("SSOCRReader", cg.PollingComponent)

CONF_THRESHOLD_TYPE = "threshold_type"
CONF_THRESHOLD_LEVEL = "threshold_level"
CONF_CROP_X = "crop_x"
CONF_CROP_Y = "crop_y"
CONF_CROP_W = "crop_w"
CONF_CROP_H = "crop_h"
CONF_DIGIT_COUNT = "digit_count"

CONF_VALUE = "value"
CONF_CONFIDENCE = "confidence"
CONF_VALIDATOR = "validator"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(SSOCRReader),
        cv.Optional(CONF_VALIDATOR): cv.use_id(value_validator.ValueValidator)
        if value_validator
        else cv.string,
        cv.Optional(CONF_CAMERA_ID): cv.use_id(esp32_camera.ESP32Camera),
        cv.Optional(CONF_VALUE): sensor.sensor_schema(),
        cv.Optional(CONF_CONFIDENCE): sensor.sensor_schema(
            unit_of_measurement="%",
            accuracy_decimals=1,
            icon="mdi:percent",
        ),
        cv.Optional("debug", default=False): cv.boolean,
        cv.Optional(CONF_THRESHOLD_TYPE, default="fixed"): cv.enum(
            {"fixed": 0}, lower=True
        ),
        cv.Optional(CONF_THRESHOLD_LEVEL, default=128): cv.int_range(min=0, max=255),
        cv.Optional(CONF_CROP_X, default=0): cv.int_range(min=0),
        cv.Optional(CONF_CROP_Y, default=0): cv.int_range(min=0),
        cv.Optional(CONF_CROP_W, default=0): cv.int_range(min=0),
        cv.Optional(CONF_CROP_H, default=0): cv.int_range(min=0),
        cv.Optional(CONF_DIGIT_COUNT, default=6): cv.int_range(min=1, max=16),
    }
).extend(cv.polling_component_schema("5s"))


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    cg.add_define("USE_SSOCR_READER")

    if config.get("debug", False):
        cg.add(var.set_debug(True))

    # Validator
    if CONF_VALIDATOR in config:
        v = await cg.get_variable(config[CONF_VALIDATOR])
        cg.add(var.set_validator(v))

    if CONF_CAMERA_ID in config:
        cam = await cg.get_variable(config[CONF_CAMERA_ID])
        cg.add(var.set_camera(cam))

    if CONF_VALUE in config:
        sens = await sensor.new_sensor(config[CONF_VALUE])
        cg.add(var.set_value_sensor(sens))

    if CONF_CONFIDENCE in config:
        sens = await sensor.new_sensor(config[CONF_CONFIDENCE])
        cg.add(var.set_confidence_sensor(sens))

    cg.add(var.set_threshold_config(config[CONF_THRESHOLD_LEVEL]))
    cg.add(
        var.set_crop_config(
            config[CONF_CROP_X],
            config[CONF_CROP_Y],
            config[CONF_CROP_W],
            config[CONF_CROP_H],
        )
    )
    cg.add(var.set_digit_config(config[CONF_DIGIT_COUNT]))

    # Inject resolution and format
    width, height = 640, 480
    pixel_format = "JPEG"

    substitutions = CORE.config.get("substitutions", {})
    if "camera_resolution" in substitutions:
        try:
            res = substitutions["camera_resolution"]
            if "x" in res:
                w, h = map(int, res.split("x"))
                width, height = w, h
        except Exception:
            pass

    if "camera_pixel_format" in substitutions:
        pixel_format = substitutions["camera_pixel_format"]

    # Bounds-check the crop against the camera resolution (per .ai/instructions.md
    # 12.8 "Config Bounds-Checking"). Values are substitutions-resolved here, so
    # the check must live in to_code() rather than in the static schema.
    crop_x = config[CONF_CROP_X]
    crop_y = config[CONF_CROP_Y]
    crop_w = config[CONF_CROP_W]
    crop_h = config[CONF_CROP_H]
    if crop_x > width:
        raise cv.Invalid(f"crop_x ({crop_x}) exceeds camera width ({width})")
    if crop_y > height:
        raise cv.Invalid(f"crop_y ({crop_y}) exceeds camera height ({height})")
    if crop_w > 0 and crop_x + crop_w > width:
        raise cv.Invalid(
            f"crop_x + crop_w ({crop_x} + {crop_w}) exceeds camera width ({width})"
        )
    if crop_h > 0 and crop_y + crop_h > height:
        raise cv.Invalid(
            f"crop_y + crop_h ({crop_y} + {crop_h}) exceeds camera height ({height})"
        )

    cg.add(var.set_resolution(width, height))
    cg.add(var.set_pixel_format_str(pixel_format))
