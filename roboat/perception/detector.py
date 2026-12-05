"""Find colored buoys in one BGR image by HSV thresholds and blob shape.

The thresholds live in a versioned JSON file (config/buoy-colors.json) so
they can be tuned on recorded video. Only solid-colored buoys are found here:
black or zebra-striped buoys and the case need the learned model later.
Config loading is pure Python; detect() imports numpy and OpenCV lazily.
"""

from dataclasses import dataclass
import json
import math
from pathlib import Path
import re

from roboat.core.map_snapshot import MAP_KINDS
from roboat.perception.types import Detection


CLASS_NAME = re.compile(r"[a-z][a-z0-9_]{0,23}")
TOP_KEYS = frozenset({"version", "note", "min_area_px", "min_fill", "aspect_range", "max_area_fraction",
                      "ignore_above_fraction", "morph_kernel_px", "max_per_class", "classes"})
CLASS_KEYS = frozenset({"name", "kind", "hsv", "height_m"})
HSV_LIMITS = (179, 255, 255)


@dataclass(frozen=True)
class ColorClass:
    name: str
    kind: str
    hsv_ranges: tuple[tuple[tuple[int, int, int], tuple[int, int, int]], ...]
    height_m: float | None


@dataclass(frozen=True)
class DetectorConfig:
    version: int
    classes: tuple[ColorClass, ...]
    min_area_px: int
    min_fill: float
    aspect_range: tuple[float, float]
    max_area_fraction: float
    ignore_above_fraction: float
    morph_kernel_px: int
    max_per_class: int


def _is_int(value):
    return type(value) is int


def _is_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _int(data, key, minimum):
    value = data.get(key)
    if not _is_int(value) or value < minimum:
        raise ValueError(f"{key} must be an integer of at least {minimum}.")
    return value


def _fraction(data, key, *, allow_zero, allow_one):
    value = data.get(key)
    ok = _is_number(value) and (value >= 0 if allow_zero else value > 0) and (value <= 1 if allow_one else value < 1)
    if not ok:
        low, high = ("[0" if allow_zero else "(0"), ("1]" if allow_one else "1)")
        raise ValueError(f"{key} must be a number in {low}, {high}.")
    return float(value)


def _hsv_triplet(value, where):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{where} must be a list of three integers [H, S, V].")
    for number, limit, channel in zip(value, HSV_LIMITS, "HSV"):
        if not _is_int(number) or not 0 <= number <= limit:
            raise ValueError(f"{where} {channel} must be an integer from 0 to {limit}.")
    return tuple(value)


def _color_class(item, index):
    where = f"classes[{index}]"
    if not isinstance(item, dict):
        raise ValueError(f"{where} must be an object.")
    unknown = sorted(set(item) - CLASS_KEYS)
    if unknown:
        raise ValueError(f"{where} has unknown keys: {', '.join(unknown)}.")
    name = item.get("name")
    if not isinstance(name, str) or not CLASS_NAME.fullmatch(name):
        raise ValueError(f"{where} name must be lowercase letters, digits, or _ (at most 24, starting with a letter).")
    where = f"Class {name!r}"
    kind = item.get("kind")
    if kind not in MAP_KINDS:
        raise ValueError(f"{where} kind must be one of {', '.join(sorted(MAP_KINDS))}.")
    ranges = item.get("hsv")
    if not isinstance(ranges, list) or not ranges:
        raise ValueError(f"{where} hsv must be a nonempty list of [low, high] ranges.")
    parsed = []
    for number, pair in enumerate(ranges):
        if not isinstance(pair, list) or len(pair) != 2:
            raise ValueError(f"{where} hsv[{number}] must be [low, high].")
        low = _hsv_triplet(pair[0], f"{where} hsv[{number}] low")
        high = _hsv_triplet(pair[1], f"{where} hsv[{number}] high")
        if any(a > b for a, b in zip(low, high)):
            raise ValueError(f"{where} hsv[{number}] low must not exceed high in any channel "
                             "(split a hue range that wraps past 179 into two ranges).")
        parsed.append((low, high))
    if "height_m" not in item:
        raise ValueError(f"{where} needs height_m (null until the buoy height is measured).")
    height = item["height_m"]
    if height is not None and (not _is_number(height) or not 0 < height <= 5):
        raise ValueError(f"{where} height_m must be null or a number of meters in (0, 5].")
    return ColorClass(name, kind, tuple(parsed), None if height is None else float(height))


def parse_config(data):
    """Validate a decoded buoy color config and return a DetectorConfig."""
    if not isinstance(data, dict):
        raise ValueError("Buoy color config must be a JSON object.")
    unknown = sorted(set(data) - TOP_KEYS)
    if unknown:
        raise ValueError(f"Unknown keys: {', '.join(unknown)}.")
    version = _int(data, "version", 1)
    if "note" in data and not isinstance(data["note"], str):
        raise ValueError("note must be a string.")
    min_area = _int(data, "min_area_px", 1)
    min_fill = _fraction(data, "min_fill", allow_zero=False, allow_one=True)
    aspect = data.get("aspect_range")
    if (not isinstance(aspect, list) or len(aspect) != 2 or not all(_is_number(value) for value in aspect)
            or not 0 < aspect[0] <= aspect[1]):
        raise ValueError("aspect_range must be [low, high] height/width ratios with 0 < low <= high.")
    max_area = _fraction(data, "max_area_fraction", allow_zero=False, allow_one=True)
    ignore_above = _fraction(data, "ignore_above_fraction", allow_zero=True, allow_one=False)
    kernel = _int(data, "morph_kernel_px", 0)
    if kernel > 31:
        raise ValueError("morph_kernel_px must be at most 31.")
    max_per_class = _int(data, "max_per_class", 1)
    classes = data.get("classes")
    if not isinstance(classes, list) or not classes:
        raise ValueError("classes must be a nonempty list.")
    parsed = tuple(_color_class(item, index) for index, item in enumerate(classes))
    names = [item.name for item in parsed]
    duplicates = sorted({name for name in names if names.count(name) > 1})
    if duplicates:
        raise ValueError(f"Duplicate class names: {', '.join(duplicates)}.")
    return DetectorConfig(version, parsed, min_area, min_fill, (float(aspect[0]), float(aspect[1])),
                          max_area, ignore_above, kernel, max_per_class)


def load_config(path):
    """Load and strictly validate a buoy color config file."""
    path = Path(path)
    try:
        with path.open(encoding="utf-8") as handle:
            data = json.load(handle)
    except (ValueError, RecursionError) as error:
        raise ValueError(f"{path.name} is not valid JSON: {error}") from error
    try:
        return parse_config(data)
    except ValueError as error:
        raise ValueError(f"{path.name}: {error}") from error


def blob_score(area, fill, min_area_px):
    """Fill fraction, discounted for blobs smaller than four times the minimum area."""
    return fill * min(1.0, area / (4 * min_area_px))


def accept_blob(width, height, area, config, image_area):
    """Return the blob's fill fraction if it passes the shape filters, else None."""
    if width <= 0 or height <= 0 or area < config.min_area_px or area > config.max_area_fraction * image_area:
        return None
    fill = area / (width * height)
    low, high = config.aspect_range
    if fill < config.min_fill or not low <= height / width <= high:
        return None
    return fill


def detect(bgr, config):
    """Detections in a BGR uint8 image, at most max_per_class per class, best first."""
    import cv2
    import numpy as np

    if getattr(bgr, "ndim", None) != 3 or bgr.shape[2] != 3 or bgr.dtype != np.uint8:
        raise ValueError("detect() needs a BGR uint8 image of shape (height, width, 3).")
    height, width = bgr.shape[:2]
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    top = int(round(config.ignore_above_fraction * height))
    size = config.morph_kernel_px
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size)) if size > 1 else None
    detections = []
    for color in config.classes:
        mask = None
        for low, high in color.hsv_ranges:
            part = cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
            mask = part if mask is None else cv2.bitwise_or(mask, part)
        if top:
            mask[:top] = 0
        if kernel is not None:
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        count, _, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
        found = []
        for index in range(1, count):
            x, y, w, h, area = (int(value) for value in stats[index])
            fill = accept_blob(w, h, area, config, width * height)
            if fill is None:
                continue
            u, v = (float(value) for value in centroids[index])
            score = round(blob_score(area, fill, config.min_area_px), 4)
            found.append(Detection(color.name, color.kind, u, v, (x, y, w, h), area, score))
        found.sort(key=lambda item: (-item.score, item.u, item.v))
        detections.extend(found[:config.max_per_class])
    return detections
