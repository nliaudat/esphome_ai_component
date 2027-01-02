"""What a search does between its models, in Python.

A port of the device's code: View, ViewScaler, CounterLocator and place_counter() of counter_finder.h,
Rotation and cut_window() of window_cut.h, prepare_digit_input() and DigitLocator of digit_boxes.h.
test_server.py checks that both still give the same results.

Pictures are height x width x 3 uint8 arrays. The arithmetic is in float32, as on the device.
"""

import math
from typing import NamedTuple

import numpy as np

F = np.float32
DEGREES = float(F(180.0) / F(3.14159265))

MASK_SIZE, BOX_SIZE = 128, 64
DIGIT_INPUT, DIGIT_MAP = 416, 104
MAX_DIGITS = 16
GREY = 127


class Counter(NamedTuple):
    """Centre and size in pixels, and how far the wheels are turned clockwise."""

    degrees: float
    x: float
    y: float
    width: float
    height: float


class View(NamedTuple):
    """A level or turned rectangle of a picture, seen as a picture of its own."""

    left: float
    top: float
    cos: float
    sin: float
    width: int
    height: int

    @staticmethod
    def whole(picture: np.ndarray) -> "View":
        return View(0.0, 0.0, 1.0, 0.0, picture.shape[1], picture.shape[0])

    @staticmethod
    def around(counter: Counter, width: int, height: int) -> "View":
        cos = math.cos(counter.degrees / DEGREES)
        sin = math.sin(counter.degrees / DEGREES)
        half_width, half_height = width / 2.0, height / 2.0
        return View(
            counter.x - cos * half_width + sin * half_height,
            counter.y - sin * half_width - cos * half_height,
            cos,
            sin,
            width,
            height,
        )

    def to_picture(self, found: Counter) -> Counter:
        """A counter found in this view, in the pixels of the picture."""
        degrees = found.degrees
        if self.sin != 0.0 or self.cos != 1.0:
            degrees += math.atan2(self.sin, self.cos) * DEGREES
        return Counter(
            degrees,
            self.left + self.cos * found.x - self.sin * found.y,
            self.top + self.sin * found.x + self.cos * found.y,
            found.width,
            found.height,
        )


def to_byte(values: np.ndarray) -> np.ndarray:
    return np.clip(values + F(0.5), 0, 255).astype(np.uint8)


def resize_weights(source: int, size: int) -> np.ndarray:
    """size x source weights of a triangle filter that widens where the picture shrinks."""
    scale = F(source) / F(size)
    reach = max(scale, F(1.0))
    centres = (np.arange(size, dtype=F) + F(0.5)) * scale
    distance = np.abs(np.arange(source, dtype=F) + F(0.5) - centres[:, None])
    weights = np.maximum(F(1.0) - distance / reach, F(0.0))
    total = weights.sum(axis=1, keepdims=True)
    return np.divide(weights, total, out=np.zeros_like(weights), where=total > 0)


def blend(weights: np.ndarray, picture: np.ndarray, axis: int) -> np.ndarray:
    """The picture resized along one axis."""
    found = np.tensordot(weights, picture.astype(F), axes=(1, axis))
    return np.moveaxis(found, 0, axis)


def sample_view(picture: np.ndarray, view: View) -> np.ndarray:
    """The view's pixels, blended from the picture's; black outside it."""
    height, width = picture.shape[:2]
    column = np.arange(view.width, dtype=F) + F(0.5)
    row = (np.arange(view.height, dtype=F) + F(0.5))[:, None]
    x = F(view.left) + F(view.cos) * column - F(view.sin) * row
    y = F(view.top) + F(view.sin) * column + F(view.cos) * row
    inside = (x >= 0) & (y >= 0) & (x < width) & (y < height)
    floor_x, floor_y = np.floor(x - F(0.5)), np.floor(y - F(0.5))
    part_x = (x - F(0.5) - floor_x)[..., None]
    part_y = (y - F(0.5) - floor_y)[..., None]
    left = np.clip(floor_x.astype(int), 0, width - 1)
    right = np.clip(floor_x.astype(int) + 1, 0, width - 1)
    upper = np.clip(floor_y.astype(int), 0, height - 1)
    lower = np.clip(floor_y.astype(int) + 1, 0, height - 1)
    pixels = picture.astype(F)
    above = pixels[upper, left] * (1 - part_x) + pixels[upper, right] * part_x
    below = pixels[lower, left] * (1 - part_x) + pixels[lower, right] * part_x
    return to_byte(above * (1 - part_y) + below * part_y) * inside[..., None]


def scale_view(picture: np.ndarray, view: View, width: int, height: int) -> np.ndarray:
    """The view shrunk or stretched to a model's input, as Pillow's resize(BILINEAR) does."""
    seen = picture if view == View.whole(picture) else sample_view(picture, view)
    narrow = to_byte(blend(resize_weights(view.width, width), seen, 1))
    return to_byte(blend(resize_weights(view.height, height), narrow, 0))


class Rotation:
    """A clockwise rotation of a picture onto a canvas that holds the whole of it."""

    def __init__(self, degrees: float, width: int, height: int) -> None:
        turn = F(math.fmod(F(degrees), 360.0))
        if turn < 0:
            turn += F(360.0)
        quarters = int(turn / F(90.0))
        if turn == F(quarters) * F(90.0):
            # Exact, so that quarter turns do not blend neighbouring pixels.
            self.cos = F((1, 0, -1, 0)[quarters & 3])
            self.sin = F((0, 1, 0, -1)[quarters & 3])
        else:
            radians = turn * F(3.14159265) / F(180.0)
            self.cos, self.sin = np.cos(radians), np.sin(radians)
        w, h = F(width), F(height)
        self.width = int(w * abs(self.cos) + h * abs(self.sin))
        self.height = int(w * abs(self.sin) + h * abs(self.cos))
        # Where the centre of the canvas pixel 0,0 lies in the picture.
        dx = F(0.5) - F(self.width) / F(2.0)
        dy = F(0.5) - F(self.height) / F(2.0)
        self.origin_x = dx * self.cos + dy * self.sin + w / F(2.0) - F(0.5)
        self.origin_y = -dx * self.sin + dy * self.cos + h / F(2.0) - F(0.5)


def turned(picture: np.ndarray, rotation: Rotation) -> np.ndarray:
    """The whole canvas, in floats; black outside the picture."""
    height, width = picture.shape[:2]
    column = np.arange(rotation.width, dtype=F)
    row = np.arange(rotation.height, dtype=F)[:, None]
    x = rotation.origin_x + column * rotation.cos + row * rotation.sin
    y = rotation.origin_y - column * rotation.sin + row * rotation.cos
    floor_x, floor_y = np.floor(x), np.floor(y)
    part_x, part_y = x - floor_x, y - floor_y
    left, top = floor_x.astype(int), floor_y.astype(int)
    pixels = picture.astype(F)
    found = np.zeros((rotation.height, rotation.width, 3), F)
    for j, weight_y in ((0, 1 - part_y), (1, part_y)):
        for i, weight_x in ((0, 1 - part_x), (1, part_x)):
            at_x, at_y = left + i, top + j
            inside = (at_x >= 0) & (at_x < width) & (at_y >= 0) & (at_y < height)
            values = pixels[np.clip(at_y, 0, height - 1), np.clip(at_x, 0, width - 1)]
            found += values * (weight_x * weight_y * inside)[..., None]
    return found


class DigitInput(NamedTuple):
    """Where the turned window lies in the model's square input."""

    left: int
    top: int
    width: int
    height: int
    canvas_width: int
    canvas_height: int


def lround(value: float) -> int:
    """Halves away from zero, as std::lround()."""
    return int(math.copysign(math.floor(abs(float(value)) + 0.5), value))


def digit_input(window: np.ndarray, degrees: float) -> tuple[np.ndarray, DigitInput]:
    """The window turned level, with grey round it, as the digit-box model was trained."""
    canvas = Rotation(degrees, window.shape[1], window.shape[0])
    scale = F(DIGIT_INPUT) / (F(1.6) * F(max(canvas.width, canvas.height)))
    width = max(lround(F(canvas.width) * scale), 1)
    height = max(lround(F(canvas.height) * scale), 1)
    place = DigitInput(
        (DIGIT_INPUT - width) // 2,
        (DIGIT_INPUT - height) // 2,
        width,
        height,
        canvas.width,
        canvas.height,
    )
    cut = blend(resize_weights(canvas.width, width), turned(window, canvas), 1)
    cut = to_byte(blend(resize_weights(canvas.height, height), cut, 0))
    square = np.full((DIGIT_INPUT, DIGIT_INPUT, 3), GREY, np.uint8)
    square[place.top : place.top + height, place.left : place.left + width] = cut
    return square, place


class Map(NamedTuple):
    """A uint8 output of a model with its quantization; data is height x width x channels."""

    data: np.ndarray
    scale: float
    zero: int

    def values(self, raw: np.ndarray) -> np.ndarray:
        return (raw.astype(F) - F(self.zero)) * F(self.scale)


def largest_piece(mask: np.ndarray) -> list:
    """Indexes of the largest connected piece of a flat MASK_SIZE x MASK_SIZE mask."""
    used = [not set_ for set_ in mask.tolist()]
    best: list = []
    for start in np.flatnonzero(mask).tolist():
        if used[start]:
            continue
        used[start] = True
        piece = [start]
        for pixel in piece:  # grows while it is walked
            x = pixel % MASK_SIZE
            for near, there in (
                (pixel - 1, x > 0),
                (pixel + 1, x < MASK_SIZE - 1),
                (pixel - MASK_SIZE, pixel >= MASK_SIZE),
                (pixel + MASK_SIZE, pixel + MASK_SIZE < MASK_SIZE * MASK_SIZE),
            ):
                if there and not used[near]:
                    used[near] = True
                    piece.append(near)
        if len(piece) > len(best):
            best = piece
    return best


def percentile(values: np.ndarray, percent: float) -> float:
    return F(np.percentile(values, percent))


def extent(mask: Map, piece: list, cos: float, sin: float, half_height: float) -> tuple:
    """Left, right, top, bottom, along and across the counter, of the main piece and of the pieces
    in line with it. Gaps of up to the height of the strip are bridged."""
    index = np.arange(MASK_SIZE * MASK_SIZE)
    column = (index % MASK_SIZE * 2 + 1).astype(F) / F(MASK_SIZE) - F(1.0)
    row = (index // MASK_SIZE * 2 + 1).astype(F) / F(MASK_SIZE) - F(1.0)
    position = column * cos + row * sin
    offset = column * -sin + row * cos
    along = np.sort(position[piece])
    across = offset[piece]
    line = percentile(across, 50)
    blob_left, blob_right = percentile(along, 2), percentile(along, 98)

    # Logit of 0.06, the mask level that is enough for a piece in line with the main one.
    in_line = (mask.values(mask.data.ravel()) > F(-2.7515353)) & (
        np.abs(offset - line) < F(1.1) * half_height
    )
    if in_line.any():
        along = np.sort(position[in_line])
        count = len(along)
        first = min(int(np.searchsorted(along, blob_left)), count - 1)
        last = min(int(np.searchsorted(along, blob_right)), count - 1)
        gap = F(2.0) * half_height
        while first > 0 and along[first] - along[first - 1] < gap:
            first -= 1
        while last < count - 1 and along[last + 1] - along[last] < gap:
            last += 1
        across = offset[
            (position >= along[first]) & (position <= along[last]) & in_line
        ]
        along = along[first : first + len(across)]
    # A few stray pixels must not move the edges.
    return (
        percentile(along, 2),
        percentile(along, 98),
        percentile(across, 5),
        percentile(across, 95),
    )


def locate_counter(mask: Map, box: Map, view_width: int, view_height: int):
    """The counter in the finder's outputs, in the pixels of the view, or None."""
    piece = largest_piece(mask.data.ravel() > mask.zero)
    if len(piece) < 8:
        return None
    index = np.array(piece)
    y = index // MASK_SIZE * BOX_SIZE // MASK_SIZE
    x = index % MASK_SIZE * BOX_SIZE // MASK_SIZE
    cells = np.unique(y * BOX_SIZE + x)
    votes = box.data.reshape(BOX_SIZE * BOX_SIZE, -1)[cells]

    def median_vote(channel: int) -> float:
        return box.values(F(np.median(votes[:, channel])))

    tilt = np.arctan2(median_vote(3), median_vote(2)) / F(2.0)
    half_height = np.exp(median_vote(5))
    cos, sin = np.cos(tilt), np.sin(tilt)
    left, right, top, bottom = extent(mask, piece, cos, sin, half_height)
    middle, centre = (left + right) / F(2.0), (top + bottom) / F(2.0)
    # The percentiles leave out a little at each end; a counter is at least a mask pixel large.
    along = max((right - left) / F(1.92), F(1.0 / MASK_SIZE))
    across = max((bottom - top) / F(1.8), F(1.0 / MASK_SIZE))

    # Undo the squash of the picture to a square; the area stays exact.
    scale_x, scale_y = F(view_width) / F(2.0), F(view_height) / F(2.0)
    width_x, width_y = cos * along * scale_x, sin * along * scale_y
    height_x, height_y = -sin * across * scale_x, cos * across * scale_y
    half_width = np.hypot(width_x, width_y)
    return Counter(
        float(np.arctan2(width_y, width_x) * F(DEGREES)),
        float((cos * middle - sin * centre + F(1.0)) * scale_x),
        float((sin * middle + cos * centre + F(1.0)) * scale_y),
        float(F(2.0) * half_width),
        float(F(2.0) * abs(width_x * height_y - width_y * height_x) / half_width),
    )


class Placement(NamedTuple):
    x: int  # camera window, in the pixels of the whole frame
    y: int
    width: int
    height: int
    rotation: float  # clockwise degrees that make the counter level


def place_counter(counter: Counter, frame_width: int, frame_height: int):
    """The camera window and the rotation for a counter, or None when much of it is outside."""
    rotation = math.remainder(-counter.degrees, 360.0)
    quarter = lround(rotation / 90.0) * 90.0
    if abs(rotation - quarter) < 0.3:
        rotation = quarter
    cos = abs(math.cos(rotation / DEGREES))
    sin = abs(math.sin(rotation / DEGREES))
    # Room for the rounding of the window, and for the pixels blended at the edges.
    margin = max(counter.height / 4.0, 8.0)
    half_x = (counter.width * cos + counter.height * sin) / 2.0 + margin
    half_y = (counter.width * sin + counter.height * cos) / 2.0 + margin

    def fit(low: float, high: float, block: int, size: int):
        # An OV2640 window: whole JPEG blocks, from a multiple of four pixels.
        first = min(max(math.floor(low), 0), size) // 4 * 4
        last = min(max(math.ceil(high), 0), size)
        whole = min((last - first + block - 1) // block * block, size // block * block)
        return (min(first, (size - whole) // 4 * 4), whole) if last > first else None

    across = fit(counter.x - half_x, counter.x + half_x, 16, frame_width)
    down = fit(counter.y - half_y, counter.y + half_y, 8, frame_height)
    if across is None or down is None:
        return None
    (left, width), (top, height) = across, down

    # How much of the counter lies on the canvas of the turned window.
    canvas = Rotation(rotation, width, height)
    turn_cos = math.cos(rotation / DEGREES)
    turn_sin = math.sin(rotation / DEGREES)
    dx = counter.x - left - width / 2.0
    dy = counter.y - top - height / 2.0
    x = dx * turn_cos - dy * turn_sin + canvas.width / 2.0
    y = dx * turn_sin + dy * turn_cos + canvas.height / 2.0
    seen_width = min(lround(x + counter.width / 2.0), canvas.width) - max(
        lround(x - counter.width / 2.0), 0
    )
    seen_height = min(lround(y + counter.height / 2.0), canvas.height) - max(
        lround(y - counter.height / 2.0), 0
    )
    # A counter that is cut off would be read with digits missing.
    if (
        seen_width < counter.width * 0.9 - 1.0
        or seen_height < counter.height * 0.9 - 1.0
    ):
        return None
    return Placement(left, top, width, height, rotation)


class Box(NamedTuple):
    """A wheel, in the pixels of the digit-box model's input."""

    x: float
    y: float
    width: float
    height: float
    score: float  # the logit


def find_boxes(heat: Map, box: Map) -> list:
    """Every wheel of the picture, best first."""
    raw = heat.data.reshape(DIGIT_MAP, DIGIT_MAP)
    padded = np.pad(raw, 1)
    highest = np.lib.stride_tricks.sliding_window_view(padded, (3, 3)).max((2, 3))
    # Logit of the score 0.3.
    peaks = np.flatnonzero((heat.values(raw) > F(-0.8472979)) & (raw >= highest))
    # The best cells; equal ones stay in the order of the picture.
    cells = sorted(peaks.tolist(), key=lambda cell: -int(raw.flat[cell]))[:64]
    votes = box.values(box.data).reshape(DIGIT_MAP * DIGIT_MAP, -1)
    stride = F(DIGIT_INPUT // DIGIT_MAP)
    boxes: list = []
    for cell in cells:
        vote = votes[cell]
        found = Box(
            (F(cell % DIGIT_MAP) + vote[0] + F(0.5)) * stride,
            (F(cell // DIGIT_MAP) + vote[1] + F(0.5)) * stride,
            np.exp(min(vote[4], F(6.0))) * stride,
            np.exp(min(vote[5], F(6.0))) * stride,
            heat.values(raw.flat[cell]),
        )
        # One wheel can have two peaks.
        if all(
            np.hypot(found.x - kept.x, found.y - kept.y)
            > F(0.6) * min(found.width, found.height, kept.width, kept.height)
            for kept in boxes
        ):
            boxes.append(found)
    return boxes


def best_row(boxes: list) -> list:
    """The wheels of the row with the largest sum of scores, from left to right."""
    best: list = []
    best_score = F(0.0)
    for seed in boxes:
        size = max(seed.width, seed.height)
        line = sorted(
            (
                other
                for other in boxes
                if abs(other.y - seed.y) < F(0.4) * size
                and F(0.65) * size < max(other.width, other.height) < F(1.55) * size
            ),
            key=lambda other: other.x,
        )
        if not line:
            continue
        gap = F(3.0) * F(np.median([other.width for other in line]))
        # A wide gap ends a row: what lies past it is something else on the same line.
        first = 0
        score = F(0.0)
        for i, other in enumerate(line):
            score += F(1.0) / (F(1.0) + np.exp(-other.score))
            if i + 1 < len(line) and line[i + 1].x - other.x <= gap:
                continue
            if score > best_score:
                best_score = score
                best = line[first : min(i + 1, first + MAX_DIGITS)]
            first = i + 1
            score = F(0.0)
    return best


def digit_zones(heat: Map, box: Map, place: DigitInput) -> list:
    """[x1, y1, x2, y2] per wheel in the turned window: the model's boxes as they are."""
    scale_x = F(place.canvas_width) / F(place.width)
    scale_y = F(place.canvas_height) / F(place.height)

    def clamped(value: float, limit: int) -> int:
        return min(max(lround(value), 0), limit)

    zones = []
    for found in best_row(find_boxes(heat, box)):
        x, y = found.x - F(place.left), found.y - F(place.top)
        width, height = found.width / F(2.0), found.height / F(2.0)
        zone = [
            clamped((x - width) * scale_x, place.canvas_width),
            clamped((y - height) * scale_y, place.canvas_height),
            clamped((x + width) * scale_x, place.canvas_width),
            clamped((y + height) * scale_y, place.canvas_height),
        ]
        if zone[0] < zone[2] and zone[1] < zone[3]:
            zones.append(zone)
    return zones
