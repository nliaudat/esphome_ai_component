"""PC test of meter_window_finder: the port of meternet's finder against numpy and Pillow.

Needs g++ (or the compiler in the CXX variable), numpy and Pillow.

    python tests/components/meter_window_finder/test_counter_finder.py
"""

import io
import math
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile

import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
COMPONENTS = HERE.parents[2] / "components"
MASK, BOX, INPUT = 128, 64, 256
MASK_QUANT, BOX_QUANT = (0.159, 165), (0.0216, 188)
LOW = 0.06


def build(folder: str) -> tuple[str, dict[str, str]]:
    """Compile finder_test.cpp; the include path has to look like ESPHome's."""
    compiler = shutil.which(os.environ.get("CXX", "g++"))
    assert compiler, "no C++ compiler found"
    # On Windows the compiler's own libraries must come before other copies on PATH.
    path = os.pathsep.join((str(Path(compiler).parent), os.environ["PATH"]))
    env = {**os.environ, "PATH": path}
    for name, header in (
        ("meter_window_finder", "counter_finder.h"),
        ("meter_window_reader", "window_cut.h"),
    ):
        target = Path(folder) / "esphome" / "components" / name
        target.mkdir(parents=True)
        shutil.copy(COMPONENTS / name / header, target)
    program = str(Path(folder) / "finder_test.exe")
    flags = ["-std=gnu++20", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{folder}"]
    subprocess.run(
        [compiler, *flags, str(HERE / "finder_test.cpp"), "-o", program],
        check=True,
        env=env,
    )
    return program, env


def vote(prob: np.ndarray, blob: np.ndarray, box: np.ndarray) -> np.ndarray:
    """vote() and join() of meternet's tools/finder_box.py; the blob's pixels are given."""
    cells = np.unique(blob * BOX // MASK, axis=0)
    v = box[cells[:, 1], cells[:, 0]]
    c2, s2 = np.median(v[:, 2:4], 0)
    t, h = math.atan2(s2, c2) / 2, math.exp(np.median(v[:, 5]))
    ax = np.array([math.cos(t), math.sin(t)])
    dn = np.array([-ax[1], ax[0]])
    p = (blob * 2 + 1) / MASK - 1
    r, c = np.nonzero(prob > LOW)
    z = (np.stack([c, r], 1) * 2 + 1) / MASK - 1
    z = z[np.abs(z @ dn - np.median(p @ dn)) < 1.1 * h]
    if len(z):
        u = np.sort(z @ ax)
        lo, hi = np.percentile(p @ ax, [2, 98])
        i = min(np.searchsorted(u, lo), len(u) - 1)
        j = min(np.searchsorted(u, hi), len(u) - 1)
        while i > 0 and u[i] - u[i - 1] < 2 * h:
            i -= 1
        while j < len(u) - 1 and u[j + 1] - u[j] < 2 * h:
            j += 1
        p = z[(z @ ax >= u[i]) & (z @ ax <= u[j])]
    a, b = np.percentile(p @ ax, [2, 98])
    lo, hi = np.percentile(p @ dn, [5, 95])
    return np.concatenate(
        [
            ax * (a + b) / 2 + dn * (lo + hi) / 2,
            ax * max((b - a) / 1.92, 1 / MASK),
            dn * max((hi - lo) / 1.8, 1 / MASK),
        ]
    )


def to_pixels(g: np.ndarray, width: int, height: int) -> tuple[float, ...]:
    """locate() of finder_box.py: degrees, centre and size in the pixels of the view."""
    k = np.array([width, height]) / 2
    a, b = g[2:4] * k, g[4:6] * k
    w = math.hypot(*a)
    return (
        math.degrees(math.atan2(a[1], a[0])),
        *((g[:2] + 1) * k),
        2 * w,
        2 * abs(a[0] * b[1] - a[1] * b[0]) / w,
    )


def quantize(values: np.ndarray, quant: tuple[float, int]) -> np.ndarray:
    """Real values as the uint8 output of a model."""
    return np.clip(np.round(values / quant[0]) + quant[1], 0, 255).astype(np.uint8)


def maps(rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """Outputs as for a tilted counter that glare broke in two, with a smaller stray piece."""
    tilt = rng.uniform(-math.pi / 2, math.pi / 2)
    ax, dn = (
        np.array([math.cos(tilt), math.sin(tilt)]),
        np.array([-math.sin(tilt), math.cos(tilt)]),
    )
    centre, half_w, half_h = (
        rng.uniform(-0.2, 0.2, 2),
        rng.uniform(0.3, 0.6),
        rng.uniform(0.06, 0.12),
    )
    grid = (np.arange(MASK) * 2 + 1) / MASK - 1
    points = np.stack(np.meshgrid(grid, grid), 2) - centre
    along, across = points @ ax, points @ dn
    on = (np.abs(along) < half_w) & (np.abs(across) < half_h)
    gap = np.abs(along - half_w * rng.uniform(0.2, 0.5)) < half_h * 0.5
    mask = np.where(on & ~gap, 6.0, -8.0) + rng.normal(0, 0.6, on.shape)
    mask[:6, :9] = 5.0
    box = rng.normal(0, 0.05, (BOX, BOX, 6))
    box[..., 2] += math.cos(2 * tilt)
    box[..., 3] += math.sin(2 * tilt)
    box[..., 4] += math.log(half_w)
    box[..., 5] += math.log(half_h)
    return mask, box


def largest_blob(mask: np.ndarray) -> np.ndarray:
    """largest_blob() of meternet's tools/finder.py."""
    todo = set(zip(*(k.tolist() for k in np.nonzero(mask)), strict=True))
    best: list[tuple[int, int]] = []
    while todo:
        stack = [todo.pop()]
        blob = []
        while stack:
            r, c = stack.pop()
            blob.append((c, r))
            for nb in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
                if nb in todo:
                    todo.remove(nb)
                    stack.append(nb)
        if len(blob) > len(best):
            best = blob
    return np.array(best)


def check_locate(run) -> None:
    """The rectangle from the mask and the votes."""
    rng = np.random.default_rng(0)
    worst = np.zeros(5)
    for i in range(40):
        mask, box = maps(rng)
        mask_q, box_q = quantize(mask, MASK_QUANT), quantize(box, BOX_QUANT)
        width, height = (800, 600) if i % 2 else (431, 431)
        job = mask_q.tobytes() + struct.pack("<fi", *MASK_QUANT)
        job += box_q.tobytes() + struct.pack("<fi", *BOX_QUANT)
        job += struct.pack("<5fii", 0, 0, 0, 0, 0, width, height)
        got = np.frombuffer(run("locate", job), np.float32)
        logit = (mask_q.astype(float) - MASK_QUANT[1]) * MASK_QUANT[0]
        prob = 1 / (1 + np.exp(-logit))
        votes = (box_q.astype(float) - BOX_QUANT[1]) * BOX_QUANT[0]
        want = to_pixels(vote(prob, largest_blob(prob > 0.5), votes), width, height)
        difference = np.abs(got - want)
        difference[0] = min(difference[0], abs(difference[0] - 360))
        worst = np.maximum(worst, difference)
    assert worst.max() < 0.1, f"degrees, x, y, width, height differ by {worst}"
    empty = quantize(np.full((MASK, MASK), -8.0), MASK_QUANT).tobytes()
    job = empty + struct.pack("<fi", *MASK_QUANT) + bytes(BOX * BOX * 6)
    job += struct.pack("<fi", *BOX_QUANT) + struct.pack("<5fii", 0, 0, 0, 0, 0, 9, 9)
    assert run("locate", job) == b"", "a counter was found in an empty mask"
    print(f"locate: within {worst.max():.3f} degrees or pixels of numpy")


def check_views(run) -> None:
    """The pictures the models get."""
    rng = np.random.default_rng(1)
    image = Image.fromarray(rng.integers(90, 170, (600, 800, 3), np.uint8))
    draw = ImageDraw.Draw(image)
    for i in range(80):
        x, y = rng.integers(0, 800), rng.integers(0, 600)
        colour = tuple(int(v) for v in rng.integers(0, 256, 3))
        draw.line((x, y, x + 60, y + 25), fill=colour, width=2 + i % 5)
    views = [(0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, INPUT, INPUT)]
    for degrees, side in ((0.0, 432), (12.0, 432), (-95.0, 700), (178.0, 120)):
        views.append((degrees, 390.5, 280.25, 0.0, 0.0, side, side, INPUT, INPUT))
    views.append((3.0, 400.0, 300.0, 0.0, 0.0, 210, 34, 320, 48))
    # As wide as the frame but taller: it reaches above and below it.
    views.append((0.0, 400.0, 300.0, 0.0, 0.0, 800, 800, INPUT, INPUT))
    job = struct.pack("<ii", *image.size) + image.tobytes()
    job += struct.pack("<i", len(views))
    job += b"".join(struct.pack("<5f4i", *view) for view in views)
    result = run("view", job)
    for degrees, x, y, _, _, width, height, out_width, out_height in views:
        size = out_width * out_height * 3
        got = np.frombuffer(result[:size], np.uint8).reshape(out_height, out_width, 3)
        result = result[size:]
        view = image
        if width:
            cos, sin = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
            left = x - cos * width / 2 + sin * height / 2
            top = y - sin * width / 2 - cos * height / 2
            view = image.transform(
                (width, height),
                Image.Transform.AFFINE,
                (cos, -sin, left, sin, cos, top),
                Image.Resampling.BILINEAR,
            )
        want = np.asarray(
            view.resize((out_width, out_height), Image.Resampling.BILINEAR)
        )
        difference = np.abs(got.astype(int) - want)
        # A pixel on the frame's edge may fall on either side of it.
        assert difference.mean() < 0.6 and np.percentile(difference, 99.9) <= 3, (
            f"view {degrees} {width}x{height}: mean {difference.mean():.2f}, "
            f"largest {difference.max()}"
        )
    print("view: as Pillow, but for rounding")


def check_place(run) -> None:
    """The zone, traced back through the turn and the window, is the counter."""
    rng = np.random.default_rng(2)
    for i in range(200):
        degrees = float(rng.uniform(-180, 180)) if i > 8 else (i - 4) * 90 + 0.2
        width, height = float(rng.uniform(150, 500)), float(rng.uniform(30, 90))
        x, y = float(rng.uniform(260, 1340)), float(rng.uniform(260, 940))
        out = run(
            "place", struct.pack("<5fii", degrees, x, y, width, height, 1600, 1200)
        )
        *numbers, rotation = out.split()
        wx, wy, ww, wh, x1, y1, x2, y2 = map(int, numbers)
        assert wx % 4 == wy % 4 == 0 and ww % 16 == wh % 8 == 0
        assert wx >= 0 and wx + ww <= 1600 and wy >= 0 and wy + wh <= 1200
        turn = math.radians(float(rotation))
        cos, sin = math.cos(turn), math.sin(turn)
        canvas_w = int(round(ww * abs(cos) + wh * abs(sin), 3))
        canvas_h = int(round(ww * abs(sin) + wh * abs(cos), 3))
        dx, dy = (x1 + x2) / 2 - canvas_w / 2, (y1 + y2) / 2 - canvas_h / 2
        back = (
            wx + ww / 2 + dx * cos + dy * sin,
            wy + wh / 2 - dx * sin + dy * cos,
        )
        fits = x - width / 2 > 100 and x + width / 2 < 1500
        if fits:
            assert math.hypot(back[0] - x, back[1] - y) < 1.5, (degrees, back, x, y)
            assert abs(x2 - x1 - width) <= 1 and abs(y2 - y1 - height) <= 1
        assert abs(math.remainder(float(rotation) + degrees, 360)) < 0.31
    for x, placed in ((-400, False), (100, False), (150, True)):
        job = struct.pack("<5fii", 0, x, 200, 300, 50, 1600, 1200)
        assert bool(run("place", job)) == placed, f"counter at {x}: placed is wrong"
    print("place: window, zone and rotation give the counter back")


def check_jpeg(run) -> None:
    """The size in a frame's header, and how far the decoder shrinks it."""
    for width, height, divisor in (
        (1600, 1200, 2),
        (432, 88, 1),
        (1280, 720, 2),
        (2560, 1920, 4),
    ):
        data = io.BytesIO()
        Image.new("RGB", (width, height)).save(data, "JPEG")
        job = struct.pack("<i", len(data.getvalue())) + data.getvalue()
        got = [int(v) for v in run("jpeg", job).split()]
        assert got == [width, height, divisor], got
    broken = data.getvalue()[:30]
    assert run("jpeg", struct.pack("<i", len(broken)) + broken) == b""
    print("jpeg: sizes read")


def check_shrink(run) -> None:
    """The rows of a decoded frame are averaged in squares."""
    pixels = np.random.default_rng(3).integers(0, 256, (16, 48, 3), np.uint8)
    for divisor in (1, 2, 4, 8):
        job = struct.pack("<iii", 48, 16, divisor) + pixels.tobytes()
        got = np.frombuffer(run("shrink", job), np.uint8)
        squares = pixels.reshape(16 // divisor, divisor, 48 // divisor, divisor, 3)
        want = np.floor(squares.mean((1, 3)) + 0.5).ravel()
        assert np.array_equal(got, want), f"divisor {divisor}"
    print("shrink: squares averaged")


def main() -> None:
    """Compile the port and compare it."""
    with tempfile.TemporaryDirectory() as folder:
        program, env = build(folder)

        def run(job: str, data: bytes) -> bytes:
            return subprocess.run(
                [program, job], input=data, stdout=subprocess.PIPE, check=True, env=env
            ).stdout

        check_views(run)
        check_locate(run)
        check_place(run)
        check_jpeg(run)
        check_shrink(run)


if __name__ == "__main__":
    main()
