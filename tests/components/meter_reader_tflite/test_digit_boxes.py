"""PC test of the autoconfig of meter_reader_tflite: digit_boxes.h with the real digit-box model, and a digit model on its zones.

Needs g++ (or the compiler in the CXX variable), numpy, Pillow and ai_edge_litert.

    python tests/components/meter_reader_tflite/test_digit_boxes.py
"""

import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile

from ai_edge_litert.interpreter import Interpreter
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
COMPONENTS = ROOT / "components"
DIGITBOX = ROOT / "samples" / "models" / "meternet_digitbox_uint8.tflite"
DIGITS = ROOT / "models" / "digit_recognizer_v43_quantized_integer_quant_uint8.tflite"
# A camera window around a counter, and what it shows.
PICTURE = ROOT / "tools" / "zoomed.jpg"
TRUTH = [0, 0, 2, 0, 1, 2, 4, 7]
INPUT = 416
PLACE = struct.Struct("<6i")


def build(folder: str) -> tuple[str, dict[str, str]]:
    """Compile digit_boxes_test.cpp; the include path has to look like ESPHome's."""
    compiler = shutil.which(os.environ.get("CXX", "g++"))
    assert compiler, "no C++ compiler found"
    # On Windows the compiler's own libraries must come before other copies on PATH.
    path = os.pathsep.join((str(Path(compiler).parent), os.environ["PATH"]))
    env = {**os.environ, "PATH": path}
    for name, header in (
        ("meter_reader_tflite", "digit_boxes.h"),
        ("meter_window_finder", "counter_finder.h"),
        ("meter_window_reader", "window_cut.h"),
    ):
        target = Path(folder) / "esphome" / "components" / name
        target.mkdir(parents=True)
        shutil.copy(COMPONENTS / name / header, target)
    program = str(Path(folder) / "digit_boxes_test.exe")
    flags = ["-std=gnu++20", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{folder}"]
    flags.append("-DUSE_METER_READER_TFLITE_AUTOCONFIG")
    source = str(HERE / "digit_boxes_test.cpp")
    subprocess.run([compiler, *flags, source, "-o", program], check=True, env=env)
    return program, env


def model(path: Path) -> Interpreter:
    interpreter = Interpreter(model_path=str(path), num_threads=4)
    interpreter.allocate_tensors()
    return interpreter


def zones_of(run, boxes: Interpreter, image: Image.Image, rotation: float) -> list:
    """The zones the component would set for this camera window."""
    job = struct.pack("<iif", *image.size, rotation) + image.tobytes()
    out = run("input", job)
    place, pixels = out[: PLACE.size], out[PLACE.size :]
    at = boxes.get_input_details()[0]["index"]
    boxes.set_tensor(at, np.frombuffer(pixels, np.uint8).reshape(1, INPUT, INPUT, 3))
    boxes.invoke()
    maps = {}
    for detail in boxes.get_output_details():
        scale, zero = detail["quantization"]
        data = boxes.get_tensor(detail["index"]).tobytes()
        maps[int(detail["shape"][-1])] = data + struct.pack("<fi", scale, zero)
    out = run("locate", place + maps[1] + maps[6])
    (count,) = struct.unpack_from("<i", out)
    return [struct.unpack_from("<4i", out, 4 + 16 * i) for i in range(count)]


def read(digits: Interpreter, image: Image.Image, zones: list) -> list:
    """(digit, confidence) per zone, as meter_reader_tflite reads them: B, G, R."""
    detail = digits.get_input_details()[0]
    output = digits.get_output_details()[0]
    height, width = detail["shape"][1:3]
    found = []
    for zone in zones:
        crop = np.array(image.crop(zone).resize((width, height), Image.BILINEAR))
        digits.set_tensor(detail["index"], crop[None, :, :, ::-1])
        digits.invoke()
        scale, zero = output["quantization"]
        value = (digits.get_tensor(output["index"])[0].astype(float) - zero) * scale
        best = int(value.argmax())
        found.append((best, float(value[best])))
    return found


def main() -> None:
    with tempfile.TemporaryDirectory() as folder:
        program, env = build(folder)

        def run(mode: str, job: bytes) -> bytes:
            return subprocess.run(
                [program, mode], input=job, capture_output=True, check=True, env=env
            ).stdout

        boxes, digits = model(DIGITBOX), model(DIGITS)
        level = Image.open(PICTURE).convert("RGB")
        # The window as it is, and of a counter turned in it, which the rotation levels again.
        for turned in (0, 7, -12, 90, 180):
            window = level.rotate(-turned, Image.BILINEAR, expand=True)
            zones = zones_of(run, boxes, window, float(-turned))
            # The zones count in the levelled window, whose centre is that of the picture.
            canvas = window.rotate(turned, Image.BILINEAR, expand=True)
            cos, sin = abs(np.cos(np.radians(turned))), abs(np.sin(np.radians(turned)))
            wide = int(window.width * cos + window.height * sin + 1e-3)
            high = int(window.width * sin + window.height * cos + 1e-3)
            left, top = (canvas.width - wide) // 2, (canvas.height - high) // 2
            canvas = canvas.crop((left, top, left + wide, top + high))
            found = read(digits, canvas, zones)
            text = [digit for digit, _ in found]
            lowest = min((sure for _, sure in found), default=0.0)
            print(
                f"turned {turned:4}: {len(zones)} wheels, read {text}, lowest {lowest:.2f}"
            )
            # The last wheel of the picture is between 6 and 7: either is a fair reading of it.
            assert text[:-1] == TRUTH[:-1] and text[-1] in (6, 7), (
                f"turned {turned}: {text} instead of {TRUTH}"
            )
        grey = Image.new("RGB", (432, 88), (127, 127, 127))
        assert not zones_of(run, boxes, grey, 0.0), "wheels in an empty picture"
    print("OK")


if __name__ == "__main__":
    main()
