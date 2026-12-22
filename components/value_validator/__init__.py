import hashlib
import logging

import esphome.codegen as cg
from esphome.components import sensor, text_sensor
import esphome.config_validation as cv
from esphome.const import CONF_ID

_LOGGER = logging.getLogger(__name__)

CODEOWNERS = ["@nliaudat"]
DEPENDENCIES = []
AUTO_LOAD = ["sensor", "text_sensor"]

value_validator_ns = cg.esphome_ns.namespace("value_validator")
ValueValidator = value_validator_ns.class_("ValueValidator", cg.Component)

CONF_ALLOW_NEGATIVE_RATES = "allow_negative_rates"
CONF_MAX_ABSOLUTE_DIFF = "max_absolute_diff"
CONF_MAX_RATE_CHANGE = "max_rate_change"
CONF_ENABLE_SMART_VALIDATION = "enable_smart_validation"
CONF_SMART_VALIDATION_WINDOW = "smart_validation_window"
CONF_HIGH_CONFIDENCE_THRESHOLD = "high_confidence_threshold"
CONF_MAX_HISTORY_SIZE = "max_history_size"
CONF_PER_DIGIT_CONFIDENCE_THRESHOLD = "per_digit_confidence_threshold"
CONF_STRICT_CONFIDENCE_CHECK = "strict_confidence_check"
CONF_FIRST_READING_DIGIT_THRESHOLD = "first_reading_digit_threshold"
CONF_MAX_CONSECUTIVE_REJECTIONS = "max_consecutive_rejections"
CONF_SMALL_NEGATIVE_TOLERANCE = "small_negative_tolerance"
CONF_PERSIST_STATE = "persist_state"
CONF_REJECTION_COUNT_SENSOR = "rejection_count_sensor"
CONF_RAW_READING_SENSOR = "raw_reading_sensor"
CONF_VALIDATOR_STATE_SENSOR = "validator_state_sensor"
CONF_ENABLE_DIAL_CORRECTION = "enable_dial_correction"
CONF_DIAL_CORRECTION_HIGH_THRESHOLD = "dial_correction_high_threshold"
CONF_DIAL_CORRECTION_LOW_THRESHOLD = "dial_correction_low_threshold"
CONF_VALIDATED_VALUE_SENSOR = "validated_value_sensor"
CONF_MAX_FLOW_RATE = "max_flow_rate"
CONF_FLOW_MARGIN = "flow_margin"
CONF_CONFIRMATION_TIME = "confirmation_time"

# Still accepted so that existing configurations build, but without effect.
DEPRECATED_OPTIONS = (
    CONF_MAX_RATE_CHANGE,
    CONF_SMART_VALIDATION_WINDOW,
    CONF_MAX_HISTORY_SIZE,
)


def _warn_deprecated(config):
    for key in DEPRECATED_OPTIONS:
        if key in config:
            _LOGGER.warning(
                "value_validator: '%s' is deprecated and has no effect. Remove it.", key
            )
    return config


CONFIG_SCHEMA = cv.All(
    cv.ensure_list(
        cv.Schema(
            {
                cv.GenerateID(): cv.declare_id(ValueValidator),
                cv.Optional(CONF_ALLOW_NEGATIVE_RATES, default=False): cv.boolean,
                cv.Optional(CONF_MAX_ABSOLUTE_DIFF, default=100): cv.positive_int,
                cv.Optional(CONF_MAX_FLOW_RATE, default=0): cv.float_range(min=0),
                cv.Optional(CONF_FLOW_MARGIN, default=1): cv.int_range(min=0),
                cv.Optional(
                    CONF_CONFIRMATION_TIME, default="5min"
                ): cv.positive_time_period_milliseconds,
                cv.Optional(CONF_MAX_RATE_CHANGE): cv.float_range(min=0, max=10),
                cv.Optional(CONF_ENABLE_SMART_VALIDATION, default=True): cv.boolean,
                cv.Optional(CONF_SMART_VALIDATION_WINDOW): cv.positive_int,
                cv.Optional(
                    CONF_HIGH_CONFIDENCE_THRESHOLD, default=0.90
                ): cv.percentage,
                cv.Optional(CONF_MAX_HISTORY_SIZE): cv.validate_bytes,
                cv.Optional(
                    CONF_PER_DIGIT_CONFIDENCE_THRESHOLD, default=0.85
                ): cv.percentage,
                cv.Optional(CONF_STRICT_CONFIDENCE_CHECK, default=False): cv.boolean,
                cv.Optional(
                    CONF_FIRST_READING_DIGIT_THRESHOLD, default=0.70
                ): cv.percentage,
                cv.Optional(
                    CONF_MAX_CONSECUTIVE_REJECTIONS, default=10
                ): cv.positive_int,
                cv.Optional(CONF_SMALL_NEGATIVE_TOLERANCE, default=5): cv.positive_int,
                cv.Optional(CONF_PERSIST_STATE, default=False): cv.boolean,
                cv.Optional(CONF_ENABLE_DIAL_CORRECTION, default=True): cv.boolean,
                cv.Optional(
                    CONF_DIAL_CORRECTION_HIGH_THRESHOLD, default=0.80
                ): cv.percentage,
                cv.Optional(
                    CONF_DIAL_CORRECTION_LOW_THRESHOLD, default=0.20
                ): cv.percentage,
                cv.Optional(CONF_REJECTION_COUNT_SENSOR): sensor.sensor_schema(
                    accuracy_decimals=0,
                    icon="mdi:counter",
                ),
                cv.Optional(CONF_RAW_READING_SENSOR): sensor.sensor_schema(
                    accuracy_decimals=0,
                    icon="mdi:eye",
                ),
                cv.Optional(
                    CONF_VALIDATOR_STATE_SENSOR
                ): text_sensor.text_sensor_schema(
                    icon="mdi:state-machine",
                ),
                cv.Optional(CONF_VALIDATED_VALUE_SENSOR): sensor.sensor_schema(
                    icon="mdi:check-circle",
                ),
                cv.Optional("debug", default=False): cv.boolean,
            }
        )
        .extend(cv.COMPONENT_SCHEMA)
        .add_extra(_warn_deprecated)
    )
)


async def to_code(config):
    cg.add_define("USE_VALUE_VALIDATOR")

    for conf in config:
        var = cg.new_Pvariable(conf[CONF_ID])
        await cg.register_component(var, conf)

        # E1: per-instance persistent-state key. Derive a stable 32-bit salt from the
        # user's YAML id so multiple persist_state validators (cold/hot meter) are
        # saved to independent NVS slots instead of colliding on one shared key.
        instance_name = str(
            conf[CONF_ID].id if hasattr(conf[CONF_ID], "id") else conf[CONF_ID]
        )
        pref_salt = int.from_bytes(
            hashlib.sha256(instance_name.encode("utf-8")).digest()[:4], "little"
        )
        cg.add(var.set_pref_key_salt(pref_salt))

        # Construct config struct
        cg.add(var.set_allow_negative_rates(conf[CONF_ALLOW_NEGATIVE_RATES]))
        cg.add(var.set_max_absolute_diff(conf[CONF_MAX_ABSOLUTE_DIFF]))
        cg.add(var.set_max_flow_rate(conf[CONF_MAX_FLOW_RATE]))
        cg.add(var.set_flow_margin(conf[CONF_FLOW_MARGIN]))
        cg.add(var.set_confirmation_time(conf[CONF_CONFIRMATION_TIME]))
        cg.add(var.set_enable_smart_validation(conf[CONF_ENABLE_SMART_VALIDATION]))
        cg.add(var.set_high_confidence_threshold(conf[CONF_HIGH_CONFIDENCE_THRESHOLD]))
        cg.add(
            var.set_per_digit_confidence_threshold(
                conf[CONF_PER_DIGIT_CONFIDENCE_THRESHOLD]
            )
        )
        cg.add(var.set_strict_confidence_check(conf[CONF_STRICT_CONFIDENCE_CHECK]))
        cg.add(
            var.set_first_reading_digit_threshold(
                conf[CONF_FIRST_READING_DIGIT_THRESHOLD]
            )
        )
        cg.add(
            var.set_max_consecutive_rejections(conf[CONF_MAX_CONSECUTIVE_REJECTIONS])
        )
        cg.add(var.set_small_negative_tolerance(conf[CONF_SMALL_NEGATIVE_TOLERANCE]))
        cg.add(var.set_persist_state(conf[CONF_PERSIST_STATE]))
        cg.add(var.set_enable_dial_correction(conf[CONF_ENABLE_DIAL_CORRECTION]))
        cg.add(
            var.set_dial_correction_high_threshold(
                conf[CONF_DIAL_CORRECTION_HIGH_THRESHOLD]
            )
        )
        cg.add(
            var.set_dial_correction_low_threshold(
                conf[CONF_DIAL_CORRECTION_LOW_THRESHOLD]
            )
        )
        cg.add(var.set_debug(conf["debug"]))

        # Optional diagnostic sensors
        if CONF_REJECTION_COUNT_SENSOR in conf:
            sens = await sensor.new_sensor(conf[CONF_REJECTION_COUNT_SENSOR])
            cg.add(var.set_rejection_count_sensor(sens))
        if CONF_RAW_READING_SENSOR in conf:
            sens = await sensor.new_sensor(conf[CONF_RAW_READING_SENSOR])
            cg.add(var.set_raw_reading_sensor(sens))
        if CONF_VALIDATOR_STATE_SENSOR in conf:
            sens = await text_sensor.new_text_sensor(conf[CONF_VALIDATOR_STATE_SENSOR])
            cg.add(var.set_validator_state_sensor(sens))
        if CONF_VALIDATED_VALUE_SENSOR in conf:
            sens = await sensor.new_sensor(conf[CONF_VALIDATED_VALUE_SENSOR])
            cg.add(var.set_validated_value_sensor(sens))
