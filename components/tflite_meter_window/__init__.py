"""Meter counter reading for tflite_micro_runtime.

The model reads a whole counter at once: its single output is a [1, slots, 11] matrix
of probabilities, with the digits 0-9 and then "no wheel" for each slot. The frame
preprocessing is the image pipeline from tflite_image.
"""

from pathlib import Path

import esphome.codegen as cg
from esphome.components.tflite_image import (
    FRAME_SCHEMA,
    build_pipeline,
    final_validate_image,
)
from esphome.components.tflite_micro_runtime import PER_MODEL_SCHEMA, declare_model
from esphome.components.tflite_model_io.model_reader import read_model_io
from esphome.components.tflite_output_processor import CONF_DECODER_ID
import esphome.config_validation as cv
from esphome.types import ConfigType

CODEOWNERS = ["@nliaudat"]
DOMAIN = "tflite_meter_window"

# The library components are loaded for the model; only this one appears in the YAML.
AUTO_LOAD = ["tflite_image", "tflite_micro_runtime"]
MULTI_CONF = True
# Loaded by meter_window_reader, it must not get an entry of its own.
MULTI_CONF_NO_DEFAULT = True

CONF_BLANK_THRESHOLD = "blank_threshold"
CONF_CONFIDENCE_THRESHOLD = "confidence_threshold"

# The same values as CLASSES and MAX_SLOTS in tflite_meter_window.h.
CLASSES = 11
MAX_SLOTS = 16

tflite_meter_window_ns = cg.esphome_ns.namespace("tflite_meter_window")
MeterWindowDecoder = tflite_meter_window_ns.class_("MeterWindowDecoder")

METER_WINDOW_SCHEMA = FRAME_SCHEMA.extend(
    {
        # A slot holds no wheel only when the model is this sure of it.
        cv.Optional(CONF_BLANK_THRESHOLD, default=0.9): cv.float_range(
            min=0.5, max=1.0
        ),
        # A reading below this is one to check.
        cv.Optional(CONF_CONFIDENCE_THRESHOLD, default=0.7): cv.float_range(
            min=0.0, max=1.0
        ),
        cv.GenerateID(CONF_DECODER_ID): cv.declare_id(MeterWindowDecoder),
    }
)

CONFIG_SCHEMA = cv.All(
    PER_MODEL_SCHEMA.extend(METER_WINDOW_SCHEMA).extend(cv.COMPONENT_SCHEMA),
    cv.only_on_esp32,
)


def validate_model_io(model_path: Path) -> None:
    """Reject a model whose output is not a matrix of digit probabilities."""
    try:
        model_io = read_model_io(model_path)
    except ValueError as err:
        raise cv.Invalid(str(err)) from err
    name = Path(str(model_path)).name
    if len(model_io.outputs) != 1:
        raise cv.Invalid(
            f"Model '{name}' declares {len(model_io.outputs)} output tensors; a "
            f"meter window model needs one"
        )
    output = model_io.outputs[0]
    shape = list(output.shape)
    if (
        output.type not in ("float32", "int8", "uint8")
        or len(shape) != 3
        or shape[0] != 1
        or not 1 <= shape[1] <= MAX_SLOTS
        or shape[2] != CLASSES
    ):
        raise cv.Invalid(
            f"Model '{name}' declares the output {output.type} {shape}; the decoder "
            f"needs [1, slots, {CLASSES}] of type float32, int8 or uint8, with at "
            f"most {MAX_SLOTS} slots"
        )
    if output.type == "float32":
        return
    # The thresholds are probabilities, so a model exported without its softmax reads wrong.
    lowest = 0 if output.type == "uint8" else -128
    low = (lowest - output.zero_point) * output.scale
    high = (lowest + 255 - output.zero_point) * output.scale
    if abs(low) > 0.01 or abs(high - 1.0) > 0.01:
        raise cv.Invalid(
            f"Model '{name}' has output values from {low:.2f} to {high:.2f}; the "
            f"decoder needs probabilities, so export the model with its softmax"
        )


def final_validate_window(config: ConfigType) -> None:
    """Check the model while validating; meter_window_reader reuses it."""
    validate_model_io(final_validate_image(config))


FINAL_VALIDATE_SCHEMA = final_validate_window


async def configure(var: cg.MockObj, config: ConfigType, model_path: Path) -> None:
    """Create the image pipeline and the decoder for one model."""
    validate_model_io(model_path)
    cg.add(var.set_input_pipeline(build_pipeline(config, model_path)))
    decoder = cg.new_Pvariable(
        config[CONF_DECODER_ID],
        config[CONF_BLANK_THRESHOLD],
        config[CONF_CONFIDENCE_THRESHOLD],
    )
    cg.add(var.set_output_decoder(decoder))


async def to_code(config: ConfigType) -> None:
    """Create the runtime helper from this entry, then the pipeline and decoder."""
    var, model_path = await declare_model(config)
    await configure(var, config, model_path)
