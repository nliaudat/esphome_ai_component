"""Component to manage TFLite Micro models and inference runtime.

Supports image (single-shot) and audio (streaming) model types,
with local file, github shorthand, and http URL model sources.
"""

from contextlib import suppress
import hashlib
import json
from pathlib import Path
import re
from urllib.parse import urljoin
import zlib

import esphome.codegen as cg
from esphome.components import esp32
import esphome.config_validation as cv
from esphome.const import (
    CONF_DEBUG,
    CONF_FILE,
    CONF_ID,
    CONF_INVERT,
    CONF_MODEL,
    CONF_PATH,
    CONF_RAW_DATA_ID,
    CONF_REF,
    CONF_REFRESH,
    CONF_TYPE,
    CONF_URL,
    KEY_CORE,
    TYPE_GIT,
    TYPE_LOCAL,
)
from esphome.core import CORE, HexInt

from .op_manifest import extract_model_ops, parse_op_table

CODEOWNERS = ["@nliaudat"]

DOMAIN = "tflite_micro_helper"

tflite_micro_helper_ns = cg.esphome_ns.namespace("tflite_micro_helper")
TFLiteMicroHelper = tflite_micro_helper_ns.class_("TFLiteMicroHelper")

CONF_MODEL_TYPE = "model_type"
CONF_COMPRESSED = "compressed"
CONF_SD_MMC_CARD_ID = "sd_mmc_card_id"
CONF_TENSOR_ARENA_SIZE = "tensor_arena_size"

CONF_INPUT_TYPE = "input_type"
CONF_INPUT_CHANNELS = "input_channels"
CONF_INPUT_WIDTH = "input_width"
CONF_INPUT_HEIGHT = "input_height"
CONF_OUTPUT_PROCESSING = "output_processing"
CONF_SCALE_FACTOR = "scale_factor"
CONF_INPUT_ORDER = "input_order"
CONF_NORMALIZE = "normalize"

CONF_PROBABILITY_CUTOFF = "probability_cutoff"
CONF_SLIDING_WINDOW_SIZE = "sliding_window_size"
CONF_FEATURES_STEP_SIZE = "features_step_size"
CONF_FEATURE_COUNT = "feature_count"

TYPE_HTTP = "http"
TYPE_SDCARD = "sdcard"
SDCARD_PREFIX = "sdcard://"


def datasize_to_bytes(value):
    try:
        value = str(value).upper().strip()
        if value.endswith("KB"):
            return int(float(value[:-2]) * 1024)
        if value.endswith("MB"):
            return int(float(value[:-2]) * 1024 * 1024)
        if value.endswith("B"):
            return int(value[:-1])
        return int(value)
    except ValueError as e:
        raise cv.Invalid(f"Invalid data size: {e}") from e


def _compute_local_file_path(url):
    h = hashlib.new("sha256")
    h.update(url.encode())
    key = h.hexdigest()[:8]
    from esphome import external_files

    base_dir = external_files.compute_local_file_dir(DOMAIN)
    return base_dir / key


def parse_model_txt_file(model_path):
    txt_path = str(Path(model_path).with_suffix(".txt"))
    if not Path(txt_path).exists():
        return None
    with Path(txt_path).open(encoding="utf-8") as f:
        content = f.read()
    config = {}
    input_match = re.search(
        r"Input\s+0:\s+\[\s*\d+\s+(\d+)\s+(\d+)\s+(\d+)\].*?numpy\.(\w+)", content
    )
    if input_match:
        config["input_height"] = int(input_match.group(1))
        config["input_width"] = int(input_match.group(2))
        config["input_channels"] = int(input_match.group(3))
        dtype = input_match.group(4)
        config["input_type"] = "float32" if dtype == "float32" else "uint8"
    output_match = re.search(r"Output\s+0:\s+\[\s*\d+\s+(\d+)\]", content)
    if output_match:
        num_classes = int(output_match.group(1))
        if num_classes == 10:
            config["scale_factor"] = 1.0
        elif num_classes == 100:
            config["scale_factor"] = 10.0
        else:
            config["scale_factor"] = 1.0
    arena_match = re.search(r"Recommended tensor_arena_size:\s+(\d+)KB", content)
    if arena_match:
        config["tensor_arena_size"] = int(arena_match.group(1)) * 1024
    ops_match = re.search(r"Total operations:\s+(\d+)", content)
    if ops_match:
        config["max_operators"] = int(ops_match.group(1)) + 5
    if re.search(r"Found \d+ DELEGATE operation", content):
        print(f"  Note: Model '{Path(txt_path).name}' contains DELEGATE ops.")
    has_softmax = bool(re.search(r"^\s+SOFTMAX:\s+\d+", content, re.MULTILINE))
    config["output_processing"] = "direct_class" if has_softmax else "softmax"
    input_dtype = config.get("input_type", "")
    has_float32_io = input_dtype == "float32"
    has_int8_weights = bool(re.search(r"<class 'numpy\.(int8|uint8)'>", content))
    if has_float32_io and has_int8_weights:
        model_name = Path(txt_path).stem + ".tflite"
        raise cv.Invalid(
            f"Model '{model_name}' uses hybrid quantization (float32 I/O + int8 weights).\n"
            f"  TFLite Micro on ESP32 does NOT support hybrid execution.\n"
            f"  Use a full integer quantized model instead."
        )
    return config


def infer_model_config_from_filename(model_filename):
    config = {}
    name = Path(model_filename).stem
    if "_GRAY" in name or "_GRAYSCALE" in name:
        config["input_channels"] = 1
        config["input_order"] = "GRAY"
    elif "_RGB" in name:
        config["input_channels"] = 3
        config["input_order"] = "RGB"
    elif "_BGR" in name:
        config["input_channels"] = 3
        config["input_order"] = "BGR"
    else:
        config["input_channels"] = 3
        config["input_order"] = "RGB"
    if "_10cls_" in name or name.endswith("_10cls"):
        config["scale_factor"] = 1.0
    elif "_100cls_" in name or name.endswith("_100cls"):
        config["scale_factor"] = 10.0
    else:
        config["scale_factor"] = 1.0
    return config


def _validate_source_shorthand(value):
    if not isinstance(value, str):
        raise cv.Invalid("Model source must be a string or dict")
    if Path(value).exists():
        return MODEL_SOURCE_SCHEMA({CONF_TYPE: TYPE_LOCAL, CONF_PATH: value})
    if value.startswith(("http://", "https://")):
        return MODEL_SOURCE_SCHEMA({CONF_TYPE: TYPE_HTTP, CONF_URL: value})
    if value.endswith(".tflite"):
        return MODEL_SOURCE_SCHEMA({CONF_TYPE: TYPE_LOCAL, CONF_PATH: value})
    if value.startswith("github://"):
        from esphome import git

        git_file = git.GitFile.from_shorthand(value)
        conf = {
            CONF_TYPE: TYPE_GIT,
            CONF_URL: git_file.git_url,
            CONF_FILE: git_file.filename,
        }
        if git_file.ref:
            conf[CONF_REF] = git_file.ref
        try:
            return MODEL_SOURCE_SCHEMA(conf)
        except cv.Invalid as e:
            raise cv.Invalid(f"Could not resolve github:// model: {value}") from e
    raise cv.Invalid(
        f"Cannot resolve model source: '{value}'. "
        f"Use a local .tflite path, github:// URL, http(s):// URL, or "
        f"{SDCARD_PREFIX}<sd_mmc_card id>/<path>."
    )


CV_GIT_SCHEMA = cv.GIT_SCHEMA
if isinstance(CV_GIT_SCHEMA, dict):
    CV_GIT_SCHEMA = cv.Schema(CV_GIT_SCHEMA)


def _process_git_source(config):
    from esphome import git

    repo_dir, _ = git.clone_or_update(
        url=config[CONF_URL],
        ref=config.get(CONF_REF),
        refresh=config.get(CONF_REFRESH, "1d"),
        domain=DOMAIN,
    )
    if not (repo_dir / config[CONF_FILE]).exists():
        raise cv.Invalid(f"File does not exist in repository: {config[CONF_FILE]}")
    return config


GIT_SCHEMA = cv.All(
    CV_GIT_SCHEMA.extend(
        {
            cv.Required(CONF_FILE): cv.string,
            cv.Optional(CONF_REFRESH, default="1d"): cv.All(
                cv.string, cv.source_refresh
            ),
        }
    ),
    _process_git_source,
)


def _download_http_model(url):
    """Download a model from an http(s) URL and return its local path.

    Supports both JSON manifests (which reference the model file) and direct
    ``.tflite`` URLs. For direct model URLs the companion ``.txt`` metadata
    file (same basename, ``.txt`` extension) is also fetched best-effort so
    image/audio model auto-config stays available.
    """
    from esphome import external_files

    path = _compute_local_file_path(url)
    if url.lower().endswith(".tflite"):
        model_path = path / Path(url).name
        external_files.download_content(url, model_path)
        # Optional companion .txt metadata file; missing is fine, config
        # auto-detection falls back to filename heuristics.
        txt_url = f"{url[:-7]}.txt"
        txt_path = path / Path(txt_url).name
        with suppress(cv.Invalid, OSError):
            external_files.download_content(txt_url, txt_path)
        return model_path

    manifest_path = path / "manifest.json"
    json_contents = external_files.download_content(url, manifest_path)
    manifest_data = json.loads(json_contents)
    model_file = manifest_data.get("model")
    if not model_file:
        raise cv.Invalid(f"Manifest at {url} does not specify a model file")
    model_url = urljoin(url, model_file)
    model_path = path / Path(model_file).name
    external_files.download_content(str(model_url), model_path)
    return model_path


def _process_http_source(config):
    _download_http_model(config[CONF_URL])
    return config


HTTP_SCHEMA = cv.All({cv.Required(CONF_URL): cv.url}, _process_http_source)

LOCAL_SCHEMA = cv.Schema({cv.Required(CONF_PATH): cv.All(cv.file_, cv.string)})


def _validate_sdcard_path(value):
    value = cv.string_strict(value)
    if not value.startswith("/"):
        value = f"/{value}"
    if value.endswith("/"):
        raise cv.Invalid(f"SD card model path must be a file, got '{value}'")
    return value


def _use_sd_mmc_card_id(value):
    """Declare the card class only when a model uses the sdcard source. IDs are
    matched by class name, so sd_mmc_card stays an optional dependency."""
    sd_mmc = cg.esphome_ns.namespace("sd_mmc_card").class_("SdMmc", cg.Component)
    return cv.use_id(sd_mmc)(value)


def _default_sdcard_build_file(config):
    """The firmware embeds the model's size and CRC32, so the same model file must
    be available at build time. By default it is looked up at the card path,
    relative to the configuration directory."""
    if CONF_FILE not in config:
        try:
            config[CONF_FILE] = cv.file_(config[CONF_PATH].lstrip("/"))
        except cv.Invalid as e:
            raise cv.Invalid(
                f"The model file '{config[CONF_PATH].lstrip('/')}' must exist next to the "
                f"configuration: the build needs it for the CRC32, size and operator "
                f"checks. Copy it there, or use the long form and set 'file:' to its "
                f"location on the build machine."
            ) from e
    return config


SDCARD_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.Required(CONF_SD_MMC_CARD_ID): cv.All(
                cv.requires_component("sd_mmc_card"), _use_sd_mmc_card_id
            ),
            cv.Required(CONF_PATH): _validate_sdcard_path,
            cv.Optional(CONF_FILE): cv.All(cv.file_, cv.string),
        }
    ),
    _default_sdcard_build_file,
)

_TYPED_MODEL_SOURCE_SCHEMA = cv.typed_schema(
    {
        TYPE_GIT: GIT_SCHEMA,
        TYPE_LOCAL: LOCAL_SCHEMA,
        TYPE_HTTP: HTTP_SCHEMA,
        TYPE_SDCARD: SDCARD_SCHEMA,
    }
)

_MODEL_SOURCE_ANY_SCHEMA = cv.Any(
    _validate_source_shorthand,
    _TYPED_MODEL_SOURCE_SCHEMA,
    msg="Not a valid model path, github:// shorthand, http(s):// URL, or sdcard:// path",
)


def MODEL_SOURCE_SCHEMA(value):
    # sdcard:// is handled outside cv.Any so that its specific errors (e.g. the
    # missing build-time copy of the model) are not replaced by the generic message.
    if isinstance(value, str) and value.startswith(SDCARD_PREFIX):
        card_id, _, card_path = value[len(SDCARD_PREFIX) :].partition("/")
        if not card_id or not card_path:
            raise cv.Invalid(
                f"Invalid SD card model source: '{value}'. "
                f"Use {SDCARD_PREFIX}<sd_mmc_card id>/<path on the card>"
            )
        return _TYPED_MODEL_SOURCE_SCHEMA(
            {
                CONF_TYPE: TYPE_SDCARD,
                CONF_SD_MMC_CARD_ID: card_id,
                CONF_PATH: f"/{card_path}",
            }
        )
    return _MODEL_SOURCE_ANY_SCHEMA(value)

PER_MODEL_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(TFLiteMicroHelper),
        cv.Required(CONF_MODEL_TYPE): cv.enum(
            {"image": "image", "audio": "audio"}, lower=True
        ),
        cv.Required(CONF_MODEL): MODEL_SOURCE_SCHEMA,
        cv.Optional(CONF_COMPRESSED, default=False): cv.boolean,
        cv.GenerateID(CONF_RAW_DATA_ID): cv.declare_id(cg.uint8),
        cv.Optional(CONF_TENSOR_ARENA_SIZE): cv.All(
            datasize_to_bytes, cv.Range(min=8 * 1024, max=2000 * 1024)
        ),
        cv.Optional(CONF_INPUT_TYPE): cv.enum(
            {"uint8": "uint8", "float32": "float32"}, lower=True
        ),
        cv.Optional(CONF_INPUT_CHANNELS): cv.int_range(min=1, max=4),
        cv.Optional(CONF_INPUT_WIDTH): cv.int_range(min=8, max=512),
        cv.Optional(CONF_INPUT_HEIGHT): cv.int_range(min=8, max=512),
        cv.Optional(CONF_OUTPUT_PROCESSING): cv.enum(
            {
                "direct_class": "direct_class",
                "softmax": "softmax",
                "argmax": "argmax",
                "logits": "logits",
                "qat_quantized": "qat_quantized",
                "experimental_scale": "experimental_scale",
                "logits_jomjol": "logits_jomjol",
                "softmax_jomjol": "softmax_jomjol",
                "auto_detect": "auto_detect",
            },
            lower=True,
        ),
        cv.Optional(CONF_SCALE_FACTOR): cv.float_range(min=0.1, max=100.0),
        cv.Optional(CONF_INPUT_ORDER): cv.enum(
            {"RGB": "RGB", "BGR": "BGR", "GRAY": "GRAY"}, upper=True
        ),
        cv.Optional(CONF_NORMALIZE): cv.boolean,
        cv.Optional(CONF_INVERT): cv.boolean,
        cv.Optional(CONF_PROBABILITY_CUTOFF): cv.percentage,
        cv.Optional(CONF_SLIDING_WINDOW_SIZE): cv.positive_int,
        cv.Optional(CONF_FEATURES_STEP_SIZE): cv.int_range(min=0, max=30),
        cv.Optional(CONF_FEATURE_COUNT): cv.int_range(min=10, max=80),
        cv.Optional(CONF_DEBUG, default=False): cv.boolean,
    }
)

def _is_sdcard_model(config):
    model = config[CONF_MODEL]
    return isinstance(model, dict) and model.get(CONF_TYPE) == TYPE_SDCARD

def _validate_compressed(config):
    """micro_wake_word embeds the audio model file itself, uncompressed and in flash."""
    if config[CONF_MODEL_TYPE] == "audio" and _is_sdcard_model(config):
        raise cv.Invalid(
            "SD card model sources are not supported for audio models yet: "
            "micro_wake_word embeds the model in flash",
            path=[CONF_MODEL],
        )
    if config[CONF_COMPRESSED] and config[CONF_MODEL_TYPE] == "audio":
        raise cv.Invalid(
            "compressed is not supported for audio models yet", path=[CONF_COMPRESSED]
        )
    if config[CONF_COMPRESSED] and _is_sdcard_model(config):
        raise cv.Invalid(
            f"'{CONF_COMPRESSED}' only applies to models stored in flash, "
            f"not to models loaded from an SD card"
        )
    return config


MULTI_CONF = True
CONFIG_SCHEMA = cv.All(PER_MODEL_SCHEMA, _validate_compressed, cv.only_on_esp32)

DEPENDENCIES = (
    ["esp32"]
    if CORE.data.get(KEY_CORE) is not None and CORE.target_platform == "esp32"
    else []
)


def resolve_model_source(entry_config):
    model_spec = entry_config[CONF_MODEL]
    if isinstance(model_spec, str):
        return _load_local_file(model_spec)
    source_type = model_spec.get(CONF_TYPE, "local")
    if source_type == "local":
        return _load_local_file(model_spec[CONF_PATH])
    if source_type == "git":
        return _load_git_file(model_spec)
    if source_type == "http":
        return _load_http_file(model_spec)
    if source_type == TYPE_SDCARD:
        # The model is read from the card at runtime; the build uses the local copy.
        return _load_local_file(model_spec[CONF_FILE])
    raise cv.Invalid(f"Unknown model source type: {source_type}")


def _load_local_file(path):
    model_path = CORE.relative_config_path(path)
    if not Path(model_path).exists():
        raise cv.Invalid(f"Model file not found: {model_path}")
    with Path(model_path).open("rb") as f:
        model_data = f.read()
    return model_path, model_data


def _load_git_file(config):
    from esphome import git

    repo_dir, _ = git.clone_or_update(
        url=config[CONF_URL],
        ref=config.get(CONF_REF),
        refresh=config.get(CONF_REFRESH, "1d"),
        domain=DOMAIN,
    )
    model_path = repo_dir / config[CONF_FILE]
    if not model_path.exists():
        raise cv.Invalid(f"Model file not found in repository: {model_path}")
    with model_path.open("rb") as f:
        model_data = f.read()
    return model_path, model_data


def _load_http_file(config):
    model_path = _download_http_model(config[CONF_URL])
    with Path(model_path).open("rb") as f:
        model_data = f.read()
    return model_path, model_data


async def to_code(config):
    if CORE.target_platform == "esp32":
        cg.add_define("USE_TFLITE_MICRO_HELPER")
        model_type = config[CONF_MODEL_TYPE]
        model_path, model_data = resolve_model_source(config)
        # Compile-time operator support check: fail config generation (before
        # compiling/flashing) when the model requires an operator the TFLM
        # operator table cannot register. The device-side check remains the
        # final safety net when no .txt report is available.
        model_ops = extract_model_ops(model_path)
        if model_ops:
            available_ops, _ = parse_op_table()
            unsupported_ops = sorted(model_ops - available_ops)
            if unsupported_ops:
                raise cv.Invalid(
                    f"Model '{Path(model_path).name}' requires operator(s) "
                    f"{', '.join(unsupported_ops)} which esp-tflite-micro 1.4.1 "
                    f"does not support.\n"
                    f"  Available operators: {', '.join(sorted(available_ops))}\n"
                    f"  Re-export the model without the unsupported operator(s) "
                    f"or choose a compatible model."
                )
        var = cg.new_Pvariable(config[CONF_ID])
        if _is_sdcard_model(config):
            # Only the path is compiled in; size and CRC32 come from the build copy.
            model_spec = config[CONF_MODEL]
            cg.add_define("USE_TFLITE_MODEL_SDCARD")
            card = await cg.get_variable(model_spec[CONF_SD_MMC_CARD_ID])
            print(
                f"  Model '{Path(model_path).name}' will be loaded from SD card "
                f"'{model_spec[CONF_SD_MMC_CARD_ID]}' at {model_spec[CONF_PATH]} "
                f"({len(model_data)} bytes not stored in flash)"
            )
            cg.add(
                var.set_sdcard_model(card, model_spec[CONF_PATH], len(model_data))
            )
        elif config[CONF_COMPRESSED]:
            # zlib stream (deflate + adler32), inflated on the device by the
            # ROM tinfl decoder, so decompression costs no extra flash.
            compressed_data = zlib.compress(model_data, 9)
            print(
                f"  Compressed model '{Path(model_path).name}': "
                f"{len(model_data)} -> {len(compressed_data)} bytes "
                f"({len(compressed_data) / len(model_data):.0%})"
            )
            rhs = [HexInt(x) for x in compressed_data]
            prog_arr = cg.progmem_array(config[CONF_RAW_DATA_ID], rhs)
            cg.add(
                var.set_compressed_model(
                    prog_arr, len(compressed_data), len(model_data)
                )
            )
        else:
            # TFLM reads the model through a cast, so align it to 16 bytes
            raw_id = config[CONF_RAW_DATA_ID]
            rhs = cg.safe_exp([HexInt(x) for x in model_data])
            cg.add_global(
                cg.RawExpression(
                    f"alignas(16) static const uint8_t {raw_id}[] PROGMEM = {rhs}"
                )
            )
            cg.add(var.set_model(cg.RawExpression(str(raw_id)), len(model_data)))
        # Per-instance CRC32 - MULTI_CONF safe, each TFLiteMicroHelper carries its own expected checksum
        crc32_val = zlib.crc32(model_data) & 0xFFFFFFFF
        cg.add(var.set_expected_crc32(crc32_val))
        cg.add(var.set_model_type(model_type))
        cg.add_build_flag("-DTF_LITE_STATIC_MEMORY")
        cg.add_build_flag("-DTF_LITE_DISABLE_X86_NEON")
        cg.add_build_flag("-DESP_NN")
        cg.add_build_flag("-DOPTIMIZED_KERNEL=esp_nn")
        # E7: MAX_OPERATORS is a process-global compile-time macro. With MULTI_CONF,
        # emitting one flag per instance would let the last one win. Compute the max
        # across ALL configured models so every instance is safe. Idempotent: every
        # to_code() call for this DOMAIN emits the same value.
        cg.add_build_flag(f"-DMAX_OPERATORS={_compute_max_operators()}")
        if config.get(CONF_DEBUG, False):
            cg.add_define("DEBUG_TFLITE_MICRO_HELPER")
            cg.add(var.set_debug(True))
        if model_type == "image":
            await _configure_image_model(config, var, model_path, model_data)
        elif model_type == "audio":
            await _configure_audio_model(config, var, model_path, model_data)
        # Pinned pair: esp-tflite-micro 1.4.x requires esp-nn >= 1.3.0, and the
        # esp-nn 1.4.x kernels fix the ESP32-S3 wrong-inference bug (issue #196).
        # 1.4.2 is a drop-in patch with more S3/P4 kernel correctness fixes
        # (pooling row stride, conv im2col padding, depthwise conv scratch).
        # Both must be bumped together - 1.4.x changed the conv/mean scratch APIs.
        esp32.add_idf_component(name="espressif/esp-tflite-micro", ref="1.4.1")
        esp32.add_idf_component(name="espressif/esp-nn", ref="1.4.2")
        if model_type == "audio":
            esp32.add_idf_component(
                name="esphome/esp-micro-speech-features", ref="1.2.3"
            )


def _compute_max_operators():
    """Compute the single MAX_OPERATORS value for the ENTIRE build.

    Build flags are process-global (cg.add_build_flag). With MULTI_CONF each
    to_code() invocation would otherwise emit its own -DMAX_OPERATORS and the
    last one wins -- silently breaking earlier models with a too-small resolver.
    All invocations therefore compute the SAME max across every configured model.

    Returns max(ops + 5) across all .txt reports, or 30 (the default) when no
    .txt report provides a count.
    """
    if CORE.config is None:
        return 30
    max_ops = 0
    for entry in CORE.config.get(DOMAIN, []):
        try:
            model_path, _ = resolve_model_source(entry)
        except cv.Invalid:
            continue
        txt_path = str(Path(model_path).with_suffix(".txt"))
        if not Path(txt_path).exists():
            continue
        with Path(txt_path).open(encoding="utf-8") as f:
            txt_content = f.read()
        ops_match = re.search(r"Total operations:\s+(\d+)", txt_content)
        if ops_match:
            max_ops = max(max_ops, int(ops_match.group(1)) + 5)
    return max_ops if max_ops > 0 else 30


async def _configure_image_model(entry, var, model_path, model_data):
    model_filename = Path(str(model_path).replace("\\", "/")).name
    auto_config = parse_model_txt_file(model_path)
    if auto_config:
        print(f"  Auto-detected image config from '{model_filename}.txt':")
        for k, v in auto_config.items():
            print(f"    {k}: {v}")
    else:
        auto_config = infer_model_config_from_filename(model_filename)
        print(
            f"  No .txt file found, using filename heuristics for '{model_filename}':"
        )
        for k, v in auto_config.items():
            print(f"    {k}: {v}")
    yaml_overrides = {}
    for yaml_key, auto_key in [
        (CONF_INPUT_TYPE, "input_type"),
        (CONF_INPUT_CHANNELS, "input_channels"),
        (CONF_INPUT_WIDTH, "input_width"),
        (CONF_INPUT_HEIGHT, "input_height"),
        (CONF_OUTPUT_PROCESSING, "output_processing"),
        (CONF_SCALE_FACTOR, "scale_factor"),
        (CONF_INPUT_ORDER, "input_order"),
        (CONF_NORMALIZE, "normalize"),
        (CONF_INVERT, "invert"),
    ]:
        if yaml_key in entry:
            yaml_overrides[auto_key] = entry[yaml_key]
    if yaml_overrides:
        auto_config.update(yaml_overrides)
    cg.add(var.set_input_type(auto_config.get("input_type", "uint8")))
    cg.add(var.set_input_channels(auto_config.get("input_channels", 3)))
    cg.add(var.set_input_width(auto_config.get("input_width", 32)))
    cg.add(var.set_input_height(auto_config.get("input_height", 20)))
    cg.add(
        var.set_output_processing(auto_config.get("output_processing", "direct_class"))
    )
    cg.add(var.set_scale_factor(auto_config.get("scale_factor", 1.0)))
    cg.add(var.set_input_order(auto_config.get("input_order", "RGB")))
    cg.add(var.set_normalize(auto_config.get("normalize", False)))
    cg.add(var.set_invert(auto_config.get("invert", False)))
    if CONF_TENSOR_ARENA_SIZE in entry:
        cg.add(var.set_tensor_arena_size(entry[CONF_TENSOR_ARENA_SIZE]))
    elif "tensor_arena_size" in auto_config:
        cg.add(var.set_tensor_arena_size(auto_config["tensor_arena_size"]))


async def _configure_audio_model(entry, var, model_path, model_data):
    cg.add_define("USE_TFLITE_STREAMING")
    auto_config = _parse_audio_config(model_path) or {}
    if CONF_TENSOR_ARENA_SIZE in entry:
        cg.add(var.set_tensor_arena_size(entry[CONF_TENSOR_ARENA_SIZE]))
    elif "tensor_arena_size" in auto_config:
        cg.add(var.set_tensor_arena_size(auto_config["tensor_arena_size"]))
    if CONF_PROBABILITY_CUTOFF in entry:
        cg.add(var.set_probability_cutoff(entry[CONF_PROBABILITY_CUTOFF]))
    elif "probability_cutoff" in auto_config:
        cg.add(var.set_probability_cutoff(auto_config["probability_cutoff"]))
    if CONF_SLIDING_WINDOW_SIZE in entry:
        cg.add(var.set_sliding_window_size(entry[CONF_SLIDING_WINDOW_SIZE]))
    elif "sliding_window_size" in auto_config:
        cg.add(var.set_sliding_window_size(auto_config["sliding_window_size"]))
    if CONF_FEATURES_STEP_SIZE in entry:
        cg.add(var.set_features_step_size(entry[CONF_FEATURES_STEP_SIZE]))
    elif "features_step_size" in auto_config:
        cg.add(var.set_features_step_size(auto_config["features_step_size"]))
    if CONF_FEATURE_COUNT in entry:
        cg.add(var.set_feature_count(entry[CONF_FEATURE_COUNT]))
    elif "feature_count" in auto_config:
        cg.add(var.set_feature_count(auto_config["feature_count"]))


def _parse_audio_config(model_path):
    txt_path = str(Path(model_path).with_suffix(".txt"))
    if not Path(txt_path).exists():
        return None
    with Path(txt_path).open(encoding="utf-8") as f:
        content = f.read()
    config = {}
    input_match = re.search(
        r"Input\s+0:\s+\[\s*\d+\s+(\d+)\s+(\d+)\].*?numpy\.(\w+)", content
    )
    if input_match:
        config["sliding_window_size"] = int(input_match.group(1))
        config["feature_count"] = int(input_match.group(2))
    arena_match = re.search(r"Recommended tensor_arena_size:\s+(\d+)KB", content)
    if arena_match:
        config["tensor_arena_size"] = int(arena_match.group(1)) * 1024
    prob_match = re.search(r"probability_cutoff:\s*([\d.]+)", content)
    if prob_match:
        config["probability_cutoff"] = float(prob_match.group(1))
    step_match = re.search(r"features_step_size:\s*(\d+)", content)
    if step_match:
        config["features_step_size"] = int(step_match.group(1))
    return config
