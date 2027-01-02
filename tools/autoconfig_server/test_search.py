"""Checks search.py, the server's port, against the device's code built from its headers.

Needs g++ (or the compiler in the CXX variable), numpy, Pillow and ai_edge_litert.

    python tools/autoconfig_server/test_search.py [picture.jpg]
"""

import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
COMPONENTS = ROOT / "components"
PICTURE = COMPONENTS / "meter_reader_tflite" / "images" / "full_frame.jpg"

os.environ["MODEL_DIR"] = str(ROOT / "samples" / "models")
sys.path.insert(0, str(HERE))
import app  # noqa: E402 -- reads the variable above
import search  # noqa: E402

COUNTER = struct.Struct("<5f")


def build(folder: str) -> str:
    compiler = shutil.which(os.environ.get("CXX", "g++"))
    assert compiler, "no C++ compiler found"
    # On Windows the compiler's own libraries must come before other copies on PATH.
    os.environ["PATH"] = os.pathsep.join(
        (str(Path(compiler).parent), os.environ["PATH"])
    )
    for name, header in (
        ("meter_reader_tflite", "digit_boxes.h"),
        ("meter_window_finder", "counter_finder.h"),
        ("meter_window_reader", "window_cut.h"),
    ):
        target = Path(folder) / "esphome" / "components" / name
        target.mkdir(parents=True)
        shutil.copy(COMPONENTS / name / header, target)
    program = str(Path(folder) / "autoconfig_core.exe")
    flags = ["-std=gnu++20", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{folder}"]
    flags.append("-DUSE_METER_READER_TFLITE_AUTOCONFIG")
    subprocess.run(
        [compiler, *flags, str(HERE / "autoconfig_core.cpp"), "-o", program], check=True
    )
    return program


class Device:
    def __init__(self, program: str) -> None:
        self.program = program

    def __call__(self, job: str, data: bytes) -> bytes:
        return subprocess.run(
            [self.program, job], input=data, capture_output=True, check=True, timeout=60
        ).stdout


def packed(output: search.Map) -> bytes:
    return output.data.tobytes() + struct.pack("<fi", output.scale, output.zero)


def same_pixels(name: str, ours: np.ndarray, theirs: bytes) -> None:
    difference = np.abs(
        ours.astype(int).ravel() - np.frombuffer(theirs, np.uint8).astype(int)
    )
    # Rounding of a blend may differ by one step.
    assert difference.max() <= 1, f"{name}: a pixel differs by {difference.max()}"
    assert (difference > 0).mean() < 0.01, (
        f"{name}: {(difference > 0).mean():.1%} differ"
    )


def close(name: str, ours, theirs, limit: float) -> None:
    assert np.allclose(ours, theirs, rtol=0, atol=limit), f"{name}: {ours} != {theirs}"


def main() -> None:
    picture = Path(sys.argv[1]) if len(sys.argv) > 1 else PICTURE
    models = app.Search()
    with tempfile.TemporaryDirectory() as folder:
        device = Device(build(folder))
        frame = Image.open(picture).convert("RGB")
        small = np.asarray(frame.reduce(2))
        size = (small.shape[1], small.shape[0])
        head = struct.pack("<ii", *size) + small.tobytes()

        # Level, turned a little, turned a lot and partly outside the picture.
        counters = [
            search.Counter(0.0, 400.0, 300.0, 230.0, 45.0),
            search.Counter(7.3, 573.0, 262.0, 219.0, 47.0),
            search.Counter(-34.0, 30.0, 20.0, 180.0, 60.0),
            search.Counter(181.0, 570.0, 260.0, 220.0, 44.0),
        ]
        views = [(search.View.whole(small), search.Counter(0, 0, 0, 0, 0), (0, 0))]
        views += [(search.View.around(c, 101, 101), c, (101, 101)) for c in counters]
        for view, counter, seen in views:
            job = head + COUNTER.pack(*counter) + struct.pack("<4i", *seen, 256, 256)
            same_pixels(
                f"view {counter}",
                search.scale_view(small, view, 256, 256),
                device("view", job),
            )

        for counter in counters:
            placed = search.place_counter(counter, 1600, 1200)
            job = COUNTER.pack(*counter) + struct.pack("<ii", 1600, 1200)
            theirs = device("place", job).split()
            if not theirs:
                assert placed is None, f"place {counter}: {placed} != nothing"
                continue
            close(f"place {counter}", placed, [float(v) for v in theirs], 1e-4)

        # The finder's outputs for the picture as it is, turned and upside down.
        found = 0
        for turn in (0, 12, 180):
            seen = np.asarray(frame.reduce(2).rotate(turn, Image.BILINEAR))
            view = search.View.whole(seen)
            outputs = app.run(models.finder, search.scale_view(seen, view, 256, 256))
            mask = app.output_map(outputs, search.MASK_SIZE, 1)
            box = app.output_map(outputs, search.BOX_SIZE, 6)
            ours = search.locate_counter(mask, box, view.width, view.height)
            job = packed(mask) + packed(box) + COUNTER.pack(0, 0, 0, 0, 0)
            theirs = device("locate", job + struct.pack("<ii", view.width, view.height))
            assert bool(theirs) == (ours is not None), f"locate at {turn}"
            if ours is not None:
                found += 1
                close(f"locate at {turn}", ours, COUNTER.unpack(theirs), 0.05)
        assert found, "the finder found no counter in any picture"

        window = frame.crop((908, 460, 908 + 480, 460 + 128))
        rows = 0
        for degrees in (0.0, 8.0, -23.5, 90.0, 180.0):
            seen = window.rotate(degrees, Image.BILINEAR, expand=True)
            pixels = np.asarray(seen)
            square, place = search.digit_input(pixels, degrees)
            job = struct.pack("<iif", *seen.size, degrees) + pixels.tobytes()
            out = device("input", job)
            where = struct.Struct("<6i")
            assert where.unpack(out[: where.size]) == tuple(place), f"input {degrees}"
            same_pixels(f"input {degrees}", square, out[where.size :])
            outputs = app.run(models.digitbox, square)
            heat = app.output_map(outputs, search.DIGIT_MAP, 1)
            box = app.output_map(outputs, search.DIGIT_MAP, 6)
            ours = search.digit_zones(heat, box, place)
            text = device("zones", out[: where.size] + packed(heat) + packed(box))
            theirs = [[int(v) for v in line.split()] for line in text.splitlines()]
            rows += bool(ours)
            assert len(ours) == len(theirs), f"zones at {degrees}: {ours} != {theirs}"
            if ours:
                close(f"zones at {degrees}", ours, theirs, 1)
        assert rows, "no wheels in any window"
    print("OK")


if __name__ == "__main__":
    main()
