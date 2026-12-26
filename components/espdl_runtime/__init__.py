"""Load and run ESP-DL (.espdl) classification models.

The ESP-DL counterpart of tflite_micro_runtime. It reuses the model source
resolution (tflite_model_source) and the output decoding
(tflite_output_processor) of the TFLite components.
"""

import logging
from pathlib import Path
import re
from urllib.parse import urlparse

import esphome.codegen as cg
from esphome.components import esp32
from esphome.components.tflite_model_source import (
    MODEL_SOURCE_SCHEMA,
    resolve_model_source,
)
from esphome.components.tflite_output_processor import (
    CONF_OUTPUT_PROCESSING,
    CONF_SCALE_FACTOR,
    OUTPUT_PROCESSING,
)
import esphome.config_validation as cv
from esphome.const import (
    CONF_DEBUG,
    CONF_ID,
    CONF_MODEL,
    CONF_RAW_DATA_ID,
    CONF_TYPE,
    CONF_URL,
)
from esphome.core import CORE, HexInt
from esphome.types import ConfigType

_LOGGER = logging.getLogger(__name__)

CODEOWNERS = ["@nliaudat"]
DEPENDENCIES = ["esp32"]
AUTO_LOAD = ["tflite_model_source", "tflite_output_processor"]
MULTI_CONF = True

DOMAIN = "espdl_runtime"
ESP_DL_VERSION = "3.3.18"
MODEL_SUFFIX = ".espdl"
# Magic of an unencrypted or encrypted ESP-DL model (v1, v2)
MODEL_MAGICS = (b"EDL1", b"EDL2")
# esp-ppq stores the weights in the order the target chip's kernels read them and
# tags each with its layout: blocks of channels for the chips with SIMD kernels,
# plain for the others.
BLOCK_LAYOUT = re.compile(rb"layout ==> \(N/(?:8|16)\)")
PLAIN_LAYOUT = re.compile(rb"layout ==> (?:NHWC|HWCN)")
# The chips ESP-DL supports, by the kernels it builds for them (its CMakeLists.txt)
BLOCK_LAYOUT_VARIANTS = ("ESP32S3", "ESP32P4", "ESP32S31")
PLAIN_LAYOUT_VARIANTS = (
    "ESP32",
    "ESP32S2",
    "ESP32C2",
    "ESP32C3",
    "ESP32C5",
    "ESP32C6",
)

CONF_INPUT_SCALE = "input_scale"
CONF_MAX_INTERNAL_SIZE = "max_internal_size"
CONF_PARAM_COPY = "param_copy"

espdl_runtime_ns = cg.esphome_ns.namespace("espdl_runtime")
EspdlRuntime = espdl_runtime_ns.class_("EspdlRuntime", cg.Component)


# The long form of an http(s) source: model: {type: http, url: ...}
HTTP_MODEL_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_TYPE): cv.one_of("http", lower=True),
        cv.Required(CONF_URL): cv.url,
    }
)


def _model_url(url: str) -> ConfigType:
    if not urlparse(url).path.lower().endswith(MODEL_SUFFIX):
        raise cv.Invalid(f"A model URL must point at an {MODEL_SUFFIX} file")
    return {CONF_URL: cv.url(url)}


def _model_source(value):
    """Accept the tflite_model_source forms, with the URL of an .espdl file.

    tflite_model_source reads a URL that does not end in .tflite as a JSON
    manifest, so both forms of an .espdl URL are handled here.
    """
    if isinstance(value, str) and value.startswith(("http://", "https://")):
        return _model_url(value)
    if isinstance(value, dict) and str(value.get(CONF_TYPE)).lower() == "http":
        return _model_url(HTTP_MODEL_SCHEMA(value)[CONF_URL])
    return MODEL_SOURCE_SCHEMA(value)


def _read_model(config: ConfigType) -> bytes:
    spec = config[CONF_MODEL]
    if CONF_URL in spec and CONF_TYPE not in spec:
        from esphome import external_files

        url = spec[CONF_URL]
        path = (
            external_files.compute_local_file_path(DOMAIN, url)
            / Path(urlparse(url).path).name
        )
        external_files.download_content(url, path)
        data = path.read_bytes()
    else:
        _, data = resolve_model_source(config)
    if data[:4] not in MODEL_MAGICS:
        raise cv.Invalid(
            f"Not an ESP-DL model: expected an {MODEL_SUFFIX} file",
            path=[CONF_MODEL],
        )
    return data


def _check_chip(data: bytes, variant: str) -> None:
    """Reject a model exported for another kind of chip.

    ESP-DL does not notice: it reads the weights in the wrong order and returns
    the same wrong class for any image.
    """
    if variant not in BLOCK_LAYOUT_VARIANTS + PLAIN_LAYOUT_VARIANTS:
        raise cv.Invalid(f"ESP-DL does not support the {variant}")
    if variant in BLOCK_LAYOUT_VARIANTS and PLAIN_LAYOUT.search(data):
        exported_for = "a chip such as the ESP32"
    elif variant in PLAIN_LAYOUT_VARIANTS and BLOCK_LAYOUT.search(data):
        exported_for = "the ESP32-S3 or ESP32-P4"
    else:
        return
    raise cv.Invalid(
        f"This model was exported for {exported_for}, not for the {variant}. "
        "Use the .espdl file exported for this chip",
        path=[CONF_MODEL],
    )


def _validate_model(config: ConfigType) -> ConfigType:
    if config[CONF_MODEL].get(CONF_TYPE) == "filesystem":
        raise cv.Invalid(
            "A model read from a filesystem is not supported yet", path=[CONF_MODEL]
        )
    _check_chip(_read_model(config), esp32.get_esp32_variant())
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(EspdlRuntime),
            cv.GenerateID(CONF_RAW_DATA_ID): cv.declare_id(cg.uint8),
            cv.Required(CONF_MODEL): _model_source,
            # Value of one pixel step. The default matches a model trained on 0..1.
            cv.Optional(CONF_INPUT_SCALE, default=1.0 / 255.0): cv.float_range(
                min=0.0, min_included=False
            ),
            cv.Optional(CONF_OUTPUT_PROCESSING, default="argmax"): cv.enum(
                OUTPUT_PROCESSING, lower=True
            ),
            cv.Optional(CONF_SCALE_FACTOR, default=1.0): cv.float_range(
                min=0.0, min_included=False
            ),
            # Internal RAM ESP-DL may use for tensors when the board has PSRAM
            cv.Optional(CONF_MAX_INTERNAL_SIZE, default=0): cv.int_range(min=0),
            # false keeps the weights in flash: less RAM, slower
            cv.Optional(CONF_PARAM_COPY, default=True): cv.boolean,
            cv.Optional(CONF_DEBUG, default=False): cv.boolean,
        }
    ).extend(cv.COMPONENT_SCHEMA),
    cv.only_on_esp32,
    _validate_model,
)


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    cg.add_define("USE_ESPDL_RUNTIME")
    data = _read_model(config)
    # ESP-DL reads the flatbuffer in place, so it must be 16-byte aligned.
    prog_arr = cg.progmem_array(
        config[CONF_RAW_DATA_ID], [HexInt(x) for x in data], align=16
    )
    cg.add(var.set_model(prog_arr, len(data)))
    cg.add(var.set_input_scale(config[CONF_INPUT_SCALE]))
    cg.add(var.set_output_processing(config[CONF_OUTPUT_PROCESSING]))
    cg.add(var.set_scale_factor(config[CONF_SCALE_FACTOR]))
    cg.add(var.set_max_internal_size(config[CONF_MAX_INTERNAL_SIZE]))
    cg.add(var.set_param_copy(config[CONF_PARAM_COPY]))
    cg.add(var.set_debug(config[CONF_DEBUG]))

    if CORE.is_esp32:
        esp32.add_idf_component(name="espressif/esp-dl", ref=ESP_DL_VERSION)
