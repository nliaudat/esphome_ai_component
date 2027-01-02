"""Component to use TensorFlow Lite Micro to read a meter."""

import os
import re

import esphome.codegen as cg
from esphome.components import button, esp32, sensor, text_sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_DISABLED_BY_DEFAULT,
    CONF_ENTITY_CATEGORY,
    CONF_FORCE_UPDATE,
    CONF_ICON,
    CONF_ID,
    CONF_INTERNAL,
    CONF_MODEL,
    CONF_NAME,
    CONF_ROTATION,
    CONF_UNIT_OF_MEASUREMENT,
)
from esphome.core import CORE
import esphome.final_validate as fv

try:
    from esphome.components import value_validator
except ImportError:
    value_validator = None

from esphome.components import esp32_camera, globals
from esphome.cpp_generator import RawExpression

# camera.Decoder only exists once the camera component of esphome/esphome#22767
# (or its merged version) is loaded.
try:
    from esphome.components import camera

    CameraDecoder = getattr(camera, "Decoder", None)
except ImportError:
    CameraDecoder = None

try:
    from esphome.components import flash_light_controller
except ImportError:
    flash_light_controller = None

try:
    from esphome.components import data_collector
except ImportError:
    data_collector = None

# A meter uses one of the two model runtimes, so neither has to be installed.
# Without its component, the import fails or yields a module without the class.
try:
    from esphome.components import tflite_micro_runtime
except ImportError:
    tflite_micro_runtime = None

try:
    from esphome.components import espdl_runtime
except ImportError:
    espdl_runtime = None

TFLiteMicroHelper = getattr(tflite_micro_runtime, "TFLiteMicroHelper", None)
EspdlRuntime = getattr(espdl_runtime, "EspdlRuntime", None)

CODEOWNERS = ["@nl"]
if CORE.target_platform == "esp32":
    DEPENDENCIES = ["esp32"]
    # meter_reader_tflite.h includes sensor, text_sensor, button and light
    # headers directly, so each has to be compiled for this component's
    # translation units regardless of which optional features the user configures.
    # (`globals` is only needed when `crop_zones_global` is used; it is referenced
    # through an ID, so the user's own globals entry loads it.)
    _AUTO_LOAD = ["esp32_camera_utils", "sensor", "text_sensor", "button", "light"]
    # flash_light_controller and data_collector are optional; not added to DEPENDENCIES here
else:
    # On host, we mock utils and remove esp32 check. The TFLite runtime only
    # validates on ESP32 (cv.only_on_esp32), so it cannot be a dependency here.
    DEPENDENCIES = []
    _AUTO_LOAD = ["sensor", "text_sensor", "button", "light"]

CONF_AUTOCONFIG = "autoconfig"


def AUTO_LOAD(config):
    if not config or CONF_AUTOCONFIG not in config:
        return _AUTO_LOAD
    from . import autoconfig

    return _AUTO_LOAD + autoconfig.auto_load(config[CONF_AUTOCONFIG])


def _autoconfig_schema(value):
    from . import autoconfig

    return autoconfig.SCHEMA(value)


CONF_CAMERA_ID = "camera_id"
CONF_DECODER_ID = "decoder_id"
CONF_BACKGROUND_INFERENCE = "background_inference"
CONF_CONFIDENCE_THRESHOLD = "confidence_threshold"
CONF_DEBUG = "debug"
CONF_DEBUG_IMAGE = "debug_image"
CONF_DEBUG_OUT_PROCESSED_IMAGE_TO_SERIAL = "debug_image_out_serial"
CONF_DEBUG_MEMORY = "debug_memory"
CONF_VALIDATOR = "validator"

CONF_PREVIEW = "preview_camera"
CONF_GENERATE_PREVIEW = "generate_preview"
CONF_START_FLASH_CALIBRATION_BUTTON = "start_flash_calibration_button"

CONF_FLASH_LIGHT_CONTROLLER = "flash_light_controller"
CONF_DATA_COLLECTOR = "data_collector"
CONF_COLLECT_LOW_CONFIDENCE = "collect_low_confidence"
CONF_COLLECT_MIN_GLOBAL_CONFIDENCE = "collect_min_global_confidence"
CONF_COLLECT_MIN_DIGIT_CONFIDENCE = "collect_min_digit_confidence"

CONF_CROP_ZONES = "crop_zones_global"

CONF_CAMERA_WINDOW = "camera_window"
CONF_CAMERA_RESOLUTION = "camera_resolution"
CONF_INPUT_ORDER = "input_order"
CONF_NORMALIZE = "normalize"

CONF_FRAME_REQUEST_TIMEOUT = "frame_request_timeout"
CONF_UNLOAD_BUTTON = "unload_button"
CONF_RELOAD_BUTTON = "reload_button"

meter_reader_tflite_ns = cg.esphome_ns.namespace("meter_reader_tflite")
MeterReaderTFLite = meter_reader_tflite_ns.class_(
    "MeterReaderTFLite", cg.PollingComponent
)


# Use the standard ESPHome sensor configuration pattern
CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(MeterReaderTFLite),
        # A tflite_micro_runtime or espdl_image id; final validation checks which
        cv.Required(CONF_MODEL): cv.use_id(cg.Component),
        cv.Optional(CONF_VALIDATOR): cv.use_id(value_validator.ValueValidator)
        if value_validator
        else cv.invalid(
            "value_validator component is not installed. Install esphome-ai-component to use this feature."
        ),
        cv.Optional(CONF_CAMERA_ID): cv.use_id(esp32_camera.ESP32Camera)
        if CORE.target_platform == "esp32"
        else cv.string,
        # Degrees, applied to the decoded frame before the crop zones are cut:
        # 90/180/270 or any angle (e.g. -13 to level a tilted digit row).
        cv.Optional(CONF_ROTATION, default=0.0): cv.float_range(min=-360, max=360),
        cv.Optional(CONF_DECODER_ID): cv.use_id(CameraDecoder)
        if CameraDecoder
        else cv.invalid(
            "decoder_id needs the camera and camera_decoder components of esphome/esphome#22767."
        ),
        cv.Optional(CONF_BACKGROUND_INFERENCE, default=True): cv.boolean,
        cv.Optional(CONF_CONFIDENCE_THRESHOLD, default=0.85): cv.float_range(
            min=0.0, max=1.0
        ),
        cv.Optional(CONF_DEBUG, default=False): cv.boolean,
        cv.Optional(CONF_DEBUG_IMAGE, default=False): cv.boolean,
        cv.Optional(
            CONF_DEBUG_OUT_PROCESSED_IMAGE_TO_SERIAL, default=False
        ): cv.boolean,
        cv.Optional(CONF_DEBUG_MEMORY, default=False): cv.boolean,
        cv.Optional("debug_camera", default=False): cv.boolean,
        cv.Optional("tensor_arena_size_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("tensor_arena_used_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("process_free_heap_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("process_free_psram_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("pool_job_efficiency_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("pool_result_efficiency_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("arena_efficiency_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("heap_fragmentation_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional(CONF_FLASH_LIGHT_CONTROLLER): cv.use_id(
            flash_light_controller.FlashLightController
        )
        if flash_light_controller
        else cv.invalid(
            "flash_light_controller component is not installed. Install esphome-ai-component to use this feature."
        ),
        cv.Optional(CONF_DATA_COLLECTOR): cv.use_id(data_collector.DataCollector)
        if data_collector
        else cv.invalid(
            "data_collector component is not installed. Install esphome-ai-component to use this feature."
        ),
        cv.Optional(CONF_COLLECT_LOW_CONFIDENCE, default=True): cv.boolean,
        cv.Optional(CONF_COLLECT_MIN_GLOBAL_CONFIDENCE, default=0.90): cv.float_range(
            min=0.0, max=1.0
        ),
        cv.Optional(CONF_COLLECT_MIN_DIGIT_CONFIDENCE, default=0.90): cv.float_range(
            min=0.0, max=1.0
        ),
        cv.Optional(CONF_CROP_ZONES): cv.use_id(globals.GlobalsComponent),
        # Finds the counter and its wheels, and sets the window, the rotation and the zones (AUTOCONFIG.md).
        cv.Optional(CONF_AUTOCONFIG): _autoconfig_schema,
        cv.Optional(CONF_FRAME_REQUEST_TIMEOUT, default=15000): cv.int_range(
            min=1000, max=60000
        ),
        # Only to override the size read from the camera's own `resolution`.
        cv.Optional(CONF_CAMERA_RESOLUTION): cv.All(
            cv.string_strict,
            cv.Length(min=5, max=12),
            lambda v: (
                v
                if re.match(r"^\d+x\d+$", v)
                else (_ for _ in ()).throw(
                    cv.Invalid(
                        f"Invalid resolution format: {v} (expected e.g. 640x480)"
                    )
                )
            ),
        ),
        # The model's own parameters (input type/shape, output processing, arena
        # size, ...) live in the tflite_micro_runtime entry that this component
        # references, so they are deliberately not duplicated here.
        cv.Optional("value_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("confidence_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("inference_logs"): cv.use_id(text_sensor.TextSensor),
        cv.Optional("main_logs"): cv.use_id(text_sensor.TextSensor),
        cv.Optional(CONF_START_FLASH_CALIBRATION_BUTTON): cv.use_id(button.Button),
        cv.Optional(CONF_GENERATE_PREVIEW, default=False): cv.boolean,
        cv.Optional("show_crop_areas", default=True): cv.boolean,
        cv.Optional("enable_flash_calibration", default=False): cv.boolean,
        cv.Optional(CONF_UNLOAD_BUTTON): cv.use_id(button.Button),
        cv.Optional(CONF_RELOAD_BUTTON): cv.use_id(button.Button),
        cv.Optional("total_inference_time_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("capture_to_publish_time_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("frame_red_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("frame_green_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("frame_blue_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("frame_brightness_sensor"): cv.use_id(sensor.Sensor),
        cv.Optional("debug_timing", default=False): cv.boolean,
        # The kind pipelines own these now; a consumer-driven runtime entry
        # states them here. Omitted input_order follows the model's channels.
        cv.Optional(CONF_INPUT_ORDER): cv.one_of("RGB", "BGR", "GRAY", upper=True),
        cv.Optional(CONF_NORMALIZE, default=False): cv.boolean,
    }
).extend(cv.polling_component_schema("60s"))


def _camera_frame_size(camera_id):
    """Return "WIDTHxHEIGHT" of the esp32_camera `resolution`, or None."""
    cameras = CORE.config.get("esp32_camera")
    if cameras is None:
        return None
    for camera_conf in cameras if isinstance(cameras, list) else [cameras]:
        if camera_id is not None and str(camera_conf.get(CONF_ID)) != str(camera_id):
            continue
        # A validated enum member, such as ESP32_CAMERA_SIZE_1600X1200
        match = re.search(r"(\d+)X(\d+)", str(camera_conf.get("resolution")))
        return f"{match.group(1)}x{match.group(2)}" if match else None
    return None


def _is_runtime(id_type, runtime):
    return runtime is not None and id_type.inherits_from(runtime)


def _validate_espdl_model(config, domain):
    """The meter hands over uint8 crops, which only espdl_image converts."""
    # A plain espdl_runtime entry copies the bytes into the int8 input tensor
    # unchanged: same size, wrong readings, no error.
    if domain != "espdl_image":
        raise cv.Invalid(
            "An ESP-DL model for a meter must be an espdl_image entry, not "
            f"{domain}",
            path=[CONF_MODEL],
        )
    model = fv.get_declaring_config(config[CONF_MODEL])
    if "frame_width" in model:
        raise cv.Invalid(
            "Remove frame_width and frame_height from the espdl_image entry: the "
            "meter already scales each crop to the model's size",
            path=[CONF_MODEL],
        )
    if CONF_INPUT_ORDER in config or config[CONF_NORMALIZE]:
        raise cv.Invalid(
            "With an ESP-DL model, set input_order, mean and std on the "
            "espdl_image entry; remove input_order and normalize here"
        )


def _final_validate(config):
    """Check the referenced model runtime and decoder."""
    # The meter runs one inference per digit, in a batch, while holding its model
    # lock. An on_result automation on the same runtime breaks that: a pending
    # result makes the next digits of the batch fail, and an automation that
    # unloads the model would wait on the lock the batch holds.
    if CONF_AUTOCONFIG in config:
        from . import autoconfig

        with cv.prepend_path(CONF_AUTOCONFIG):
            autoconfig.final_validate(config[CONF_AUTOCONFIG], config)
    full_config = fv.full_config.get()
    id_path = full_config.get_path_for_id(config[CONF_MODEL])
    model_type = full_config.get_config_for_path(id_path).type
    if not (
        _is_runtime(model_type, TFLiteMicroHelper)
        or _is_runtime(model_type, EspdlRuntime)
    ):
        raise cv.Invalid(
            "model must be the id of a tflite_micro_runtime or espdl_image entry",
            path=[CONF_MODEL],
        )
    if _is_runtime(model_type, EspdlRuntime):
        _validate_espdl_model(config, id_path[0])
    runtime = fv.get_declaring_config(config[CONF_MODEL])
    if runtime.get("on_result"):
        raise cv.Invalid(
            "meter_reader_tflite cannot use a model that has on_result: remove "
            "on_result, or use the meter's value_sensor",
            path=[CONF_MODEL],
        )
    utils = fv.full_config.get().get("esp32_camera_utils")
    if isinstance(utils, list):
        utils = utils[0] if utils else None
    if config[CONF_ROTATION] != 0 and utils and utils.get(CONF_ROTATION, 0) != 0:
        raise cv.Invalid(
            "Set the rotation once, on meter_reader_tflite; remove it from "
            "esp32_camera_utils (the esp32_camera_utils block is no longer needed)",
            path=[CONF_ROTATION],
        )
    if CONF_DECODER_ID not in config:
        return config
    decoder = fv.get_declaring_config(config[CONF_DECODER_ID])
    output_type = decoder.get("output_type")
    output_type = str(getattr(output_type, "enum_value", output_type))
    if not output_type.endswith("PIXEL_FORMAT_RGB888"):
        raise cv.Invalid(
            "meter_reader_tflite needs a decoder with output_type: RGB888",
            path=[CONF_DECODER_ID],
        )
    if decoder.get("rotation", 0) != 0:
        raise cv.Invalid(
            "Leave the decoder's rotation at 0 and set the rotation on "
            "meter_reader_tflite, which the crop zones follow",
            path=[CONF_DECODER_ID],
        )
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config):
    """Code generation for the component."""

    var = cg.new_Pvariable(config[CONF_ID])

    cg.add_global(
        cg.RawStatement(
            '#include "esphome/components/meter_reader_tflite/meter_reader_tflite.h"'
        )
    )
    await cg.register_component(var, config)

    cg.add_define("USE_METER_READER_TFLITE")

    # Register validator
    if CONF_VALIDATOR in config:
        cg.add_define("USE_VALUE_VALIDATOR")
        v = await cg.get_variable(config[CONF_VALIDATOR])
        cg.add(var.set_validator(v))

    if CORE.target_platform == "esp32":
        cam = await cg.get_variable(config[CONF_CAMERA_ID])
        cg.add(var.set_camera(cam))
    else:
        cg.add_define("USE_HOST_MOCK_CAMERA")
        cg.add_define("USE_HOST")
        # On host, we don't set a real camera object.

    cg.add(var.set_confidence_threshold(config[CONF_CONFIDENCE_THRESHOLD]))

    if CONF_INPUT_ORDER in config:
        cg.add(var.set_input_order(config[CONF_INPUT_ORDER]))
    if config[CONF_NORMALIZE]:
        cg.add(var.set_normalize(True))

    # The model itself is loaded, validated and post-processed by the referenced
    # tflite_micro_runtime instance (MULTI_CONF, one entry per model).
    model_id, model_var = await cg.get_variable_with_full_id(config[CONF_MODEL])
    if _is_runtime(model_id.type, EspdlRuntime):
        cg.add_define("USE_METER_READER_ESPDL")
    cg.add(var.set_tflite(model_var))

    if "show_crop_areas" in config:
        cg.add(var.set_show_crop_areas(config["show_crop_areas"]))

    # The camera's frame size. A window, applied at run time, makes it smaller.
    res = (
        config.get(CONF_CAMERA_RESOLUTION)
        or _camera_frame_size(config.get(CONF_CAMERA_ID))
        or "640x480"
    )
    width, height = map(int, res.split("x"))
    # Validate pixel_format from YAML substitutions
    VALID_PIXEL_FORMATS = ("RGB888", "RGB565", "GRAYSCALE", "YUV422", "JPEG")
    pixel_format = CORE.config.get("substitutions", {}).get(
        "camera_pixel_format", "RGB888"
    )
    if pixel_format not in VALID_PIXEL_FORMATS:
        raise cv.Invalid(
            f"Invalid camera_pixel_format: '{pixel_format}'. Must be one of {VALID_PIXEL_FORMATS}"
        )
    cg.add(var.set_camera_image_format(width, height, pixel_format))

    # Find esp32_camera_utils instance to allow updating its helper sensors and for rotation detection
    camera_utils_id = None
    if "esp32_camera_utils" in CORE.config:
        conf = CORE.config["esp32_camera_utils"]
        # Handle list if multiple instances (though usually singleton or first one)
        if isinstance(conf, list) and len(conf) > 0:
            conf = conf[0]

        if CONF_ID in conf:
            camera_utils_id = conf[CONF_ID]

    if camera_utils_id:
        # esp32_camera_utils is auto-loaded, so it exists even when the user writes
        # no esp32_camera_utils block; the meter configures it.
        utils_var = await cg.get_variable(camera_utils_id)
        cg.add(var.set_esp32_camera_utils(utils_var))
        if config[CONF_ROTATION] != 0:
            cg.add(utils_var.set_rotation(config[CONF_ROTATION]))
            cg.add_define("USE_CAMERA_ROTATOR")

    # Auto-enable rotation if esp32_camera_utils is present
    cg.add_define("USE_SERVICE_DEBUG")

    if config.get(CONF_DEBUG_IMAGE, False):
        cg.add_define("DEBUG_METER_READER_TFLITE")
        cg.add(var.set_debug_mode(True))

        cg.add(var.set_camera_image_format(640, 480, "JPEG"))

        component_dir = os.path.dirname(os.path.abspath(__file__))
        debug_image_path = os.path.join(component_dir, "debug.jpg")

        if not os.path.exists(debug_image_path):
            raise cv.Invalid(f"Debug image not found at {debug_image_path}")
        with open(debug_image_path, "rb") as f:
            debug_image_data = f.read()

        debug_image_id = f"{config[CONF_ID]}_debug_image"
        cg.add_global(
            cg.RawStatement(
                f"static const uint8_t {debug_image_id}[] = {{{', '.join(f'0x{x:02x}' for x in debug_image_data)}}};"
            )
        )

        cg.add(
            var.set_debug_image(cg.RawExpression(debug_image_id), len(debug_image_data))
        )

    if config.get(CONF_DEBUG, False):
        cg.add_define("DEBUG_METER_READER_TFLITE")
        # The runtime's own diagnostics are build-wide defines emitted by
        # tflite_micro_runtime / tflite_model_debug; a model's verbose logging is
        # switched per instance with `debug: true` on its runtime entry.
        cg.add(var.set_debug_mode(True))

    if config.get(CONF_DEBUG_OUT_PROCESSED_IMAGE_TO_SERIAL, False):
        cg.add_define("DEBUG_OUT_PROCESSED_IMAGE_TO_SERIAL")

    if config.get("debug_camera", False):
        cg.add_build_flag("-DDEBUG_ESP32_CAMERA_UTILS")

    if config.get(CONF_GENERATE_PREVIEW, False):
        cg.add(var.set_generate_preview(True))

    if config.get(CONF_DEBUG_MEMORY, False):
        cg.add_define("DEBUG_METER_READER_MEMORY")
        cg.add(var.set_debug_memory_enabled(True))

        # Helper to create and register a sensor
        async def create_sensor(name, unit, accuracy_decimals=0, icon="mdi:memory"):
            # Create a manual ID for the new sensor
            sens_id = cv.declare_id(sensor.Sensor)(f"{config[CONF_ID]}_{name}")
            sens_conf = {
                CONF_ID: sens_id,
                CONF_NAME: name.replace("_", " ").title(),
                CONF_DISABLED_BY_DEFAULT: False,
                CONF_INTERNAL: False,
                CONF_ICON: icon,
                CONF_FORCE_UPDATE: False,
                CONF_ENTITY_CATEGORY: cv.entity_category("diagnostic"),
                CONF_UNIT_OF_MEASUREMENT: unit,
            }

            # sens = await sensor.new_sensor(sens_conf)
            sens = await sensor.new_sensor(sens_conf)

            cg.add(sens.set_accuracy_decimals(accuracy_decimals))
            # Icon is set via config now
            return sens

        # Tensor Arena Size
        s = await create_sensor("tensor_arena_size", "B", 0)
        cg.add(var.set_tensor_arena_size_sensor(s))

        # Tensor Arena Used
        s = await create_sensor("tensor_arena_used", "B", 0)
        cg.add(var.set_tensor_arena_used_sensor(s))

        # Process Free Heap
        s = await create_sensor("process_free_heap", "B", 0)
        cg.add(var.set_process_free_heap_sensor(s))

        # Process Free PSRAM
        s = await create_sensor("process_free_psram", "B", 0)
        cg.add(var.set_process_free_psram_sensor(s))

    # Check for web_server component to enable preview handler
    if "web_server" in CORE.config:
        cg.add_define("USE_WEB_SERVER")

        # We need the WebServerBase component for add_handler
        # It is usually available as 'web_server_base' in config if web_server is used.
        if "web_server_base" in CORE.config:
            ws_config = CORE.config["web_server_base"]
            if isinstance(ws_config, list):
                ws_config = ws_config[0]
            ws_id = ws_config[CONF_ID]
            ws_var = await cg.get_variable(ws_id)
            cg.add(var.set_web_server(ws_var))
        else:
            # Fallback to default ID assumption
            ws_base_id = cv.declare_id(
                cg.esphome_ns.namespace("web_server_base").class_("WebServerBase")
            )("web_server_base")
            ws_var = await cg.get_variable(ws_base_id)
            cg.add(var.set_web_server(ws_var))

    # Handle crop zones (either global or local)
    if CONF_CROP_ZONES in config:
        cg.add_define("USE_METER_READER_CROP_ZONES_GLOBAL")
        crop_global = await cg.get_variable(config[CONF_CROP_ZONES])
        cg.add(var.set_crop_zones_global(crop_global))

    if not config[CONF_BACKGROUND_INFERENCE]:
        cg.add_define("METER_READER_TFLITE_FOREGROUND_INFERENCE")

    # Decode frames with a camera_decoder instead of the built-in decode (optional)
    if CONF_DECODER_ID in config:
        cg.add_define("USE_ESP32_CAMERA_UTILS_DECODER")
        decoder = await cg.get_variable(config[CONF_DECODER_ID])
        cg.add(var.set_decoder(decoder))

    # Set flash light controller if configured (optional)
    if CONF_FLASH_LIGHT_CONTROLLER in config:
        cg.add_define("USE_FLASH_LIGHT_CONTROLLER")
        flash_controller = await cg.get_variable(config[CONF_FLASH_LIGHT_CONTROLLER])
        cg.add(var.set_flash_controller(flash_controller))

    if CONF_DATA_COLLECTOR in config:
        dc = await cg.get_variable(config[CONF_DATA_COLLECTOR])
        cg.add(var.set_data_collector(dc))
        cg.add(var.set_collect_low_confidence(config[CONF_COLLECT_LOW_CONFIDENCE]))
        if CONF_COLLECT_MIN_GLOBAL_CONFIDENCE in config:
            cg.add(
                var.set_collect_min_global_confidence(
                    config[CONF_COLLECT_MIN_GLOBAL_CONFIDENCE]
                )
            )
        if CONF_COLLECT_MIN_DIGIT_CONFIDENCE in config:
            cg.add(
                var.set_collect_min_digit_confidence(
                    config[CONF_COLLECT_MIN_DIGIT_CONFIDENCE]
                )
            )
        cg.add_define("USE_DATA_COLLECTOR")

    # Set timeout parameters
    if CONF_FRAME_REQUEST_TIMEOUT in config:
        cg.add(var.set_frame_request_timeout(config[CONF_FRAME_REQUEST_TIMEOUT]))

    # Optional: Debug memory sensors
    sensor_keys = [
        "tensor_arena_size_sensor",
        "tensor_arena_used_sensor",
        "process_free_heap_sensor",
        "process_free_psram_sensor",
        "pool_job_efficiency_sensor",
        "pool_result_efficiency_sensor",
        "arena_efficiency_sensor",
        "heap_fragmentation_sensor",
    ]
    for key in sensor_keys:
        if key in config:
            sens = await cg.get_variable(config[key])
            setter_name = f"set_{key}"
            cg.add(getattr(var, setter_name)(sens))

    if "value_sensor" in config:
        value_sensor = await cg.get_variable(config["value_sensor"])
        cg.add(var.set_value_sensor(value_sensor))

    if "confidence_sensor" in config:
        confidence_sensor = await cg.get_variable(config["confidence_sensor"])
        cg.add(var.set_confidence_sensor(confidence_sensor))

    if "inference_logs" in config:
        inference_logs = await cg.get_variable(config["inference_logs"])
        cg.add(var.set_inference_logs(inference_logs))

    if "main_logs" in config:
        main_logs = await cg.get_variable(config["main_logs"])
        cg.add(var.set_main_logs(main_logs))

    if CONF_START_FLASH_CALIBRATION_BUTTON in config:
        b = await cg.get_variable(config[CONF_START_FLASH_CALIBRATION_BUTTON])
        cg.add(
            b.set_on_press_callback(
                cg.Lambda(f"id({var.get_id()})->start_flash_calibration();")
            )
        )

    if config.get("enable_flash_calibration", False):
        cg.add(var.set_enable_flash_calibration(True))

    if config.get("debug_timing", False):
        cg.add_define("DEBUG_METER_READER_TIMING")
        cg.add(var.set_debug_timing(True))

    for key, setter in (
        ("frame_red_sensor", var.set_frame_red_sensor),
        ("frame_green_sensor", var.set_frame_green_sensor),
        ("frame_blue_sensor", var.set_frame_blue_sensor),
        ("frame_brightness_sensor", var.set_frame_brightness_sensor),
    ):
        if key in config:
            s = await cg.get_variable(config[key])
            cg.add(setter(s))

    if "total_inference_time_sensor" in config:
        s = await cg.get_variable(config["total_inference_time_sensor"])
        cg.add(var.set_total_inference_time_sensor(s))

    if "capture_to_publish_time_sensor" in config:
        s = await cg.get_variable(config["capture_to_publish_time_sensor"])
        cg.add(var.set_capture_to_publish_time_sensor(s))

    if CONF_UNLOAD_BUTTON in config:
        b = await cg.get_variable(config[CONF_UNLOAD_BUTTON])
        cg.add(var.set_unload_button(b))

    if CONF_RELOAD_BUTTON in config:
        b = await cg.get_variable(config[CONF_RELOAD_BUTTON])
        cg.add(var.set_reload_button(b))

    if CONF_AUTOCONFIG in config:
        from . import autoconfig

        await autoconfig.to_code(config[CONF_AUTOCONFIG], config, var)
