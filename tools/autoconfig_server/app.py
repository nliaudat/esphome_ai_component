"""Prototype of the autoconfig server: one full camera picture in, the reader's settings as JSON out.

POST /api/autoconfig with the JPEG as the body and the key in X-Api-Key, unless PUBLIC=1 opens the server to all. Nothing is stored.
"""

import hmac
import io
import os
from pathlib import Path
import threading
import time

from ai_edge_litert.interpreter import Interpreter
from flask import Flask, jsonify, request
import numpy as np
from PIL import Image
import search as steps

VERSION = 1
HERE = Path(__file__).resolve().parent
MODELS = Path(os.environ.get("MODEL_DIR", HERE / "models"))

# As in the autoconfig of meter_reader_tflite.
FINDER_INPUT = 256
CUT_WIDTH, CUT_HEIGHT = 320, 48
CLOSE_UP_MIN, CLOSE_UP_MAX = 16, 2048
MIN_ROTATION = 5.0
MIN_DIGITS = 3
MAX_PIXELS = 1600 * 1200


class FairUse:
    """Limits the searches of a public server, per address and in all. A restart forgets."""

    def __init__(self, per_hour: int, per_day: int) -> None:
        self.per_hour, self.per_day = per_hour, per_day
        self.searches: list = []  # (time, address) of the last day
        self.lock = threading.Lock()

    def allows(self, address: str) -> bool:
        with self.lock:
            now = time.monotonic()
            self.searches = [s for s in self.searches if now - s[0] < 86400]
            mine = sum(a == address and now - t < 3600 for t, a in self.searches)
            if mine >= self.per_hour or len(self.searches) >= self.per_day:
                return False
            self.searches.append((now, address))
            return True


def client_address() -> str:
    # Cloud Run's front end adds the caller's address at the end of X-Forwarded-For; what stands before it
    # is whatever the caller sent. Anywhere else the header is not to be trusted at all.
    forwarded = request.headers.get("X-Forwarded-For", "")
    if forwarded and "K_SERVICE" in os.environ:
        return forwarded.rsplit(",", 1)[-1].strip()
    return request.remote_addr or ""


class SearchError(Exception):
    """The picture cannot be used; the message is for the device's status."""


def load(name: str) -> Interpreter:
    interpreter = Interpreter(model_path=str(MODELS / f"meternet_{name}_uint8.tflite"))
    interpreter.allocate_tensors()
    return interpreter


def run(model: Interpreter, pixels: np.ndarray) -> list:
    """The model's outputs as search.Map, without the batch dimension."""
    detail = model.get_input_details()[0]
    model.set_tensor(detail["index"], pixels.reshape(detail["shape"]))
    model.invoke()
    outputs = []
    for out in model.get_output_details():
        scale, zero = out["quantization"]
        outputs.append(
            steps.Map(model.get_tensor(out["index"])[0], float(scale), int(zero))
        )
    return outputs


def output_map(outputs: list, size: int, channels: int) -> steps.Map:
    for output in outputs:
        shape = output.data.shape
        if len(shape) == 3 and shape[0] == size and shape[2] == channels:
            return output
    raise RuntimeError(f"the model has no {size}x{size}x{channels} output")


class Search:
    def __init__(self) -> None:
        self.finder, self.updown, self.digitbox = (
            load(name) for name in ("finder", "updown", "digitbox")
        )
        # An interpreter runs one request at a time.
        self.lock = threading.Lock()

    def find_counter(self, picture: np.ndarray) -> steps.Counter:
        """The counter in the pixels of the picture: a look at all of it, then a close-up."""
        counter = None
        for _ in range(2):
            if counter is None:
                view = steps.View.whole(picture)
            else:
                side = min(max(round(counter.width * 2), CLOSE_UP_MIN), CLOSE_UP_MAX)
                view = steps.View.around(counter, side, side)
            outputs = run(
                self.finder,
                steps.scale_view(picture, view, FINDER_INPUT, FINDER_INPUT),
            )
            found = steps.locate_counter(
                output_map(outputs, steps.MASK_SIZE, 1),
                output_map(outputs, steps.BOX_SIZE, 6),
                view.width,
                view.height,
            )
            if found is not None:
                counter = found if counter is None else view.to_picture(found)
            elif counter is None:
                raise SearchError("No counter found")
        return counter

    def upside_down(self, picture: np.ndarray, counter: steps.Counter) -> bool:
        view = steps.View.around(
            counter, max(round(counter.width), 1), max(round(counter.height), 1)
        )
        cut = steps.scale_view(picture, view, CUT_WIDTH, CUT_HEIGHT)
        level, other = (
            run(self.updown, pixels)[0].data.flat[0]
            for pixels in (cut, cut[::-1, ::-1].copy())  # the other by 180 degrees
        )
        return level > other

    def digit_zones(self, window: np.ndarray, rotation: float) -> list:
        square, place = steps.digit_input(window, rotation)
        outputs = run(self.digitbox, square)
        return steps.digit_zones(
            output_map(outputs, steps.DIGIT_MAP, 1),
            output_map(outputs, steps.DIGIT_MAP, 6),
            place,
        )

    def __call__(self, frame: Image.Image) -> dict:
        # The finder needs no more than about 1000 pixels; the device shrinks the frame the same way.
        divisor = 1
        while frame.width / divisor > 1024 and divisor < 8:
            divisor *= 2
        picture = frame.reduce(divisor) if divisor > 1 else frame
        pixels = np.asarray(picture)
        with self.lock:
            counter = self.find_counter(pixels)
            if self.upside_down(pixels, counter):
                counter = counter._replace(degrees=counter.degrees + 180.0)
            scale = frame.width / picture.width
            counter = steps.Counter(
                counter.degrees, *(value * scale for value in counter[1:])
            )
            placed = steps.place_counter(counter, *frame.size)
            if placed is None:
                raise SearchError("The counter is not within the frame")
            left, top, wide, high, rotation = placed
            quarter = steps.lround(rotation / 90.0) * 90.0
            if abs(rotation - quarter) < MIN_ROTATION:
                rotation = float(quarter)
            window = frame.crop((left, top, left + wide, top + high))
            zones = self.digit_zones(np.asarray(window), rotation)
        if len(zones) < MIN_DIGITS:
            raise SearchError("No digit wheels found")
        return {
            "frame": list(frame.size),
            "window": {"x": left, "y": top, "width": wide, "height": high},
            "rotation": round(rotation, 2),
            "zones": zones,
        }


def create_app(api_key: str | None = None) -> Flask:
    api_key = api_key or os.environ.get("API_KEY", "")
    # Open to all only when asked for: a forgotten key must not do it.
    public = os.environ.get("PUBLIC") == "1"
    if not api_key and not public:
        raise RuntimeError("Set API_KEY, or PUBLIC=1 to answer anyone")
    search = Search()
    fair_use = FairUse(
        int(os.environ.get("FAIR_USE_PER_HOUR", "10")),
        int(os.environ.get("FAIR_USE_PER_DAY", "200")),
    )
    app = Flask(__name__)
    app.config["MAX_CONTENT_LENGTH"] = 2 * 1024 * 1024

    def reply(status: int, **body):
        return jsonify(version=VERSION, ok=status == 200, **body), status

    @app.get("/health")
    def health():
        return reply(200)

    @app.post("/api/autoconfig")
    def autoconfig():
        if not public and not hmac.compare_digest(
            request.headers.get("X-Api-Key", "").encode(), api_key.encode()
        ):
            return reply(401, error="Wrong API key")
        if public and not fair_use.allows(client_address()):
            return reply(429, error="Fair use limit reached, try again later")
        # The picture is held in memory only, and dropped before the answer leaves.
        try:
            body = io.BytesIO(request.get_data(cache=False))
            with body, Image.open(body, formats=["JPEG"]) as image:
                if image.width * image.height > MAX_PIXELS:
                    return reply(413, error="The picture is too large")
                frame = image.convert("RGB")
        except OSError:
            return reply(400, error="Not a JPEG")
        try:
            return reply(200, **search(frame))
        except SearchError as error:
            return reply(422, error=str(error))
        finally:
            frame.close()

    return app
