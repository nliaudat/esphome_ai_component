"""Compare the window a board gave to the meter window model with the same cut made on the PC.

meter_window_reader logs a reading's camera frame and window after request_dump(), with `window_dump: true`.
This script takes them out of a saved log, cuts the frame as the training windows were cut, and shows how far the
two windows differ. With ai-edge-litert installed, it also reads both with the model.

    esphome logs my_config.yaml > board.log
    python tools/compare_meter_window.py board.log --save windows.png
"""

import argparse
import base64
import io
import math
from pathlib import Path
import re
import sys

import numpy as np
from PIL import Image

MODEL = Path(__file__).parents[1] / "samples/models/meternet_reader_uint8.tflite"
START = re.compile(
    r"Dump start: frame (\d+) bytes, window (\d+)x(\d+), zone (\d+),(\d+),(\d+),(\d+), "
    r"rotation (-?[\d.]+), read '(\d*)' ([\d.]+)"
)
PIECE = re.compile(r"Dump (frame|window) (\d+) ([A-Za-z0-9+/]+=*)")
NO_WHEEL = 10
BLANK_THRESHOLD = 0.9


class DumpError(Exception):
    """The log holds no complete dump."""


def join(pieces: dict[int, bytes], size: int, name: str) -> bytes:
    """Put the pieces together, or say which one is missing."""
    data = b""
    while len(data) < size:
        if len(data) not in pieces:
            raise DumpError(f"the {name} misses the line of byte {len(data)} of {size}")
        data += pieces[len(data)]
    if len(data) != size:
        raise DumpError(f"the {name} has {len(data)} bytes, not {size}")
    return data


def read_dump(text: str) -> tuple[re.Match, bytes, bytes]:
    """The header, frame and window of the last dump of a log."""
    header = None
    pieces: dict[str, dict[int, bytes]] = {}
    for line in text.splitlines():
        if match := START.search(line):
            header, pieces = match, {"frame": {}, "window": {}}
        elif header and (match := PIECE.search(line)):
            pieces[match[1]][int(match[2])] = base64.b64decode(match[3])
    if header is None:
        raise DumpError("no 'Dump start' line")
    frame = join(pieces["frame"], int(header[1]), "frame")
    window = join(pieces["window"], int(header[2]) * int(header[3]) * 3, "window")
    return header, frame, window


def turn(image: Image.Image, degrees: float) -> Image.Image:
    """Turn a picture clockwise onto the board's canvas. Pillow's rotate() rounds the canvas up, which moves a zone."""
    cos, sin = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    width = int(round(image.width * abs(cos) + image.height * abs(sin), 3))
    height = int(round(image.width * abs(sin) + image.height * abs(cos), 3))
    left = image.width / 2 - cos * width / 2 - sin * height / 2
    top = image.height / 2 + sin * width / 2 - cos * height / 2
    return image.transform(
        (width, height),
        Image.Transform.AFFINE,
        (cos, sin, left, -sin, cos, top),
        Image.Resampling.BILINEAR,
    )


def read_window(window: np.ndarray, model: Path) -> str | None:
    """The digits and the confidence, by the rule of tflite_meter_window. None without ai-edge-litert."""
    try:
        from ai_edge_litert.interpreter import Interpreter
    except ImportError:
        return None
    reader = Interpreter(model_path=str(model))
    reader.allocate_tensors()
    reader.set_tensor(reader.get_input_details()[0]["index"], window[None])
    reader.invoke()
    digits, confidence = "", 1.0
    for slot in reader.get_tensor(reader.get_output_details()[0]["index"])[0] / 256.0:
        if slot[NO_WHEEL] >= BLANK_THRESHOLD:
            confidence = min(confidence, slot[NO_WHEEL])
            break
        digits += str(slot[:NO_WHEEL].argmax())
        confidence = min(confidence, slot[:NO_WHEEL].max())
    return f"{digits} {confidence:.3f}"


def main() -> int:
    """Compare the last dump of the log."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("log", type=Path, help="a saved log with a dump")
    parser.add_argument("--model", type=Path, default=MODEL)
    parser.add_argument(
        "--save", type=Path, help="picture of the board's window above the PC's"
    )
    args = parser.parse_args()
    try:
        header, frame, data = read_dump(
            args.log.read_text(encoding="utf8", errors="replace")
        )
    except DumpError as err:
        print(f"No complete dump in {args.log}: {err}")
        return 1

    width, height, *zone = (int(header[i]) for i in range(2, 8))
    rotation = float(header[8])
    board = np.frombuffer(data, np.uint8).reshape(height, width, 3)
    image = Image.open(io.BytesIO(frame)).convert("RGB")
    size = image.size
    if rotation:
        image = turn(image, rotation)
    pc = np.asarray(image.crop(zone).resize((width, height), Image.Resampling.BILINEAR))

    difference = board.astype(int) - pc
    size_text = f"{size[0]}x{size[1]}"
    print(f"Frame {size_text}, zone {zone}, rotation {rotation:g}")
    print(
        f"Difference in grey levels: mean {np.abs(difference).mean():.2f}, "
        f"99% within {np.percentile(np.abs(difference), 99):.0f}, "
        f"largest {np.abs(difference).max()}"
    )
    red, green, blue = difference.mean((0, 1))
    print(f"Mean shift: red {red:+.2f}, green {green:+.2f}, blue {blue:+.2f}")
    swapped = np.abs(board[..., ::-1].astype(int) - pc).mean()
    if swapped < np.abs(difference).mean():
        print("The board's window fits better with red and blue swapped")

    print(f"Board:               {header[9]} {float(header[10]):.3f}")
    if (on_pc := read_window(board, args.model)) is None:
        print("Install ai-edge-litert to read the windows on the PC too")
    else:
        print(f"PC, board's window:  {on_pc}")
        print(f"PC, its own window:  {read_window(pc, args.model)}")
    if args.save:
        both = Image.fromarray(np.vstack((board, pc)))
        both.resize((width * 3, height * 6), Image.Resampling.NEAREST).save(args.save)
        print(f"Saved {args.save}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
