"""PC test of meter_window_reader: the window cut against Pillow, which cut the training windows.

Needs g++ (or the compiler in the CXX variable), numpy and Pillow.

    python tests/components/meter_window_reader/test_window_cut.py
"""

import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile

import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
COMPONENT = HERE.parents[2] / "components" / "meter_window_reader"
WINDOW = (320, 48)


def _picture(width: int, height: int) -> Image.Image:
    """A frame with fine strokes, colours and noise."""
    rng = np.random.default_rng(0)
    image = Image.fromarray(rng.integers(90, 170, (height, width, 3), np.uint8))
    draw = ImageDraw.Draw(image)
    for i in range(60):
        x, y = rng.integers(0, width), rng.integers(0, height)
        colour = tuple(int(v) for v in rng.integers(0, 256, 3))
        draw.line((x, y, x + 40, y + 25), fill=colour, width=1 + i % 4)
    return image


def main() -> None:
    """Compile cut_test.cpp, run its checks and compare windows with Pillow's."""
    compiler = shutil.which(os.environ.get("CXX", "g++"))
    assert compiler, "no C++ compiler found"
    # On Windows the compiler's own libraries must come before other copies on PATH.
    path = os.pathsep.join((str(Path(compiler).parent), os.environ["PATH"]))
    env = {**os.environ, "PATH": path}
    with tempfile.TemporaryDirectory() as folder:
        program = str(Path(folder) / "cut_test.exe")
        flags = ["-std=gnu++20", "-O2", "-Wall", "-Wextra", "-Werror"]
        source = str(HERE / "cut_test.cpp")
        subprocess.run(
            [compiler, *flags, f"-I{COMPONENT}", source, "-o", program],
            check=True,
            env=env,
        )
        subprocess.run([program], check=True, env=env)
        print("geometry: quarter turns, colour order and zone limits are right")

        image = _picture(640, 480)
        # Shrinking, growing, and one of each.
        for zone in ((20, 100, 620, 190), (200, 200, 400, 230), (50, 10, 550, 50)):
            head = struct.pack("<iifiiiiii", *image.size, 0.0, *zone, *WINDOW)
            result = subprocess.run(
                [program, "cut"],
                input=head + image.tobytes(),
                stdout=subprocess.PIPE,
                check=True,
                env=env,
            )
            window = np.frombuffer(result.stdout, np.uint8).reshape(48, 320, 3)
            expected = np.asarray(image.crop(zone).resize(WINDOW, Image.BILINEAR))
            worst = np.abs(window.astype(int) - expected).max()
            assert worst <= 1, f"zone {zone}: a pixel differs by {worst}"
    print("window: within 1 grey level of Pillow")


if __name__ == "__main__":
    main()
