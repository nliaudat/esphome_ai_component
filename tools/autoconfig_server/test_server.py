"""PC test of the autoconfig server on a full frame of the camera, without Docker.

Needs numpy, Pillow, Flask and ai_edge_litert.

    python tools/autoconfig_server/test_server.py [picture.jpg]
"""

import io
import os
from pathlib import Path
import sys
import time

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
COMPONENTS = ROOT / "components"
PICTURE = COMPONENTS / "meter_reader_tflite" / "images" / "full_frame.jpg"
DIGITS = ROOT / "models" / "digit_recognizer_v43_quantized_integer_quant_uint8.tflite"
TRUTH = [0, 0, 2, 4, 0, 6, 2, 8]  # what the meter showed in PICTURE


def read(image: Image.Image, zones: list) -> list:
    """(digit, confidence) per zone, as meter_reader_tflite reads them: B, G, R."""
    from ai_edge_litert.interpreter import Interpreter

    digits = Interpreter(model_path=str(DIGITS))
    digits.allocate_tensors()
    detail, output = digits.get_input_details()[0], digits.get_output_details()[0]
    height, width = detail["shape"][1:3]
    found = []
    for zone in zones:
        crop = np.array(image.crop(zone).resize((width, height), Image.BILINEAR))
        digits.set_tensor(detail["index"], crop[None, :, :, ::-1])
        digits.invoke()
        scale, zero = output["quantization"]
        value = (digits.get_tensor(output["index"])[0].astype(float) - zero) * scale
        found.append((int(value.argmax()), round(float(value.max()), 2)))
    return found


def main() -> None:
    picture = Path(sys.argv[1]) if len(sys.argv) > 1 else PICTURE
    os.environ["MODEL_DIR"] = str(ROOT / "samples" / "models")
    sys.path.insert(0, str(HERE))
    import app  # noqa: PLC0415 -- reads the variable above

    client = app.create_app("test-key").test_client()
    url, key = "/api/autoconfig", {"X-Api-Key": "test-key"}
    body = picture.read_bytes()

    assert client.post(url, data=body).status_code == 401
    assert client.post(url, data=b"not a picture", headers=key).status_code == 400
    grey = io.BytesIO()
    Image.new("RGB", (1600, 1200), (127, 127, 127)).save(grey, "JPEG")
    empty = client.post(url, data=grey.getvalue(), headers=key)
    assert empty.status_code == 422, empty.json

    start = time.monotonic()
    reply = client.post(url, data=body, headers=key)
    print(f"{time.monotonic() - start:.2f} s", reply.status_code, reply.json)
    assert reply.status_code == 200, reply.json
    if picture != PICTURE:
        return
    # The window as the server says the camera should take it, turned level.
    window = reply.json["window"]
    seen = Image.open(picture).convert("RGB")
    seen = seen.crop(
        (
            window["x"],
            window["y"],
            window["x"] + window["width"],
            window["y"] + window["height"],
        )
    )
    found = read(
        seen.rotate(-reply.json["rotation"], Image.BILINEAR, expand=True),
        reply.json["zones"],
    )
    print("read", found)
    assert [digit for digit, _ in found] == TRUTH
    os.environ["PUBLIC"] = "1"
    public = app.create_app().test_client()
    # Past the key check: refused for what it sends.
    assert public.post(url, data=b"not a picture").status_code == 400
    os.environ["FAIR_USE_PER_HOUR"] = "2"
    limited = app.create_app().test_client()
    answers = [limited.post(url, data=b"x").status_code for _ in range(3)]
    assert answers == [400, 400, 429], answers
    # Another address has its own count.
    other = {"REMOTE_ADDR": "192.0.2.1"}
    assert limited.post(url, data=b"x", environ_base=other).status_code == 400
    print("OK")


if __name__ == "__main__":
    main()
