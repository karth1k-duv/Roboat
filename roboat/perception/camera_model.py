"""Pinhole camera models from ZED factory calibration or nominal lens data.

Intrinsics follow OpenCV: x right, y down, z forward. Lens distortion is
ignored: the ZED frames we read are not rectified, and at buoy ranges the
distortion error is small next to detection noise. Scaling a calibration to a
resolution it was not made for is an approximation.
"""

import configparser
from dataclasses import dataclass, replace
import math
from pathlib import Path


# ZED one-eye resolution of each calibration section.
ZED_SECTIONS = {"2K": (2208, 1242), "FHD": (1920, 1080), "HD": (1280, 720), "VGA": (672, 376)}
# Approximate ZED 2i focal length in pixels at HD (1280x720), by lens option.
ZED2I_HD_FOCAL_PX = {"2.1mm": 527.0, "4mm": 1055.0}
ZED2I_BASELINE_M = 0.12


def _check_positive(value, label):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{label} must be a positive finite number.")


@dataclass(frozen=True)
class CameraModel:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    baseline_m: float | None
    source: str

    def __post_init__(self):
        for label in ("width", "height"):
            value = getattr(self, label)
            if type(value) is not int or value <= 0:
                raise ValueError(f"Camera {label} must be a positive integer.")
        _check_positive(self.fx, "fx")
        _check_positive(self.fy, "fy")
        for label in ("cx", "cy"):
            value = getattr(self, label)
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"{label} must be a finite number.")
        if self.baseline_m is not None:
            _check_positive(self.baseline_m, "Baseline")

    def scaled(self, width, height):
        """Return the same camera at another resolution (intrinsics scale linearly)."""
        sx, sy = width / self.width, height / self.height
        return replace(self, width=width, height=height, fx=self.fx * sx, fy=self.fy * sy,
                       cx=self.cx * sx, cy=self.cy * sy)

    def ray(self, u, v):
        """Optical-frame ray through pixel (u, v), scaled so z == 1."""
        return ((u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0)


def _section_order(width):
    """Section names to try: exact or nearest larger first, then nearest smaller."""
    by_width = sorted(ZED_SECTIONS, key=lambda name: ZED_SECTIONS[name][0])
    larger = [name for name in by_width if ZED_SECTIONS[name][0] >= width]
    smaller = [name for name in reversed(by_width) if ZED_SECTIONS[name][0] < width]
    return larger + smaller


def _number(section, key, label):
    try:
        value = float(section[key])
    except (KeyError, ValueError) as error:
        raise ValueError(f"{label} is missing or not a number.") from error
    if not math.isfinite(value):
        raise ValueError(f"{label} must be finite.")
    return value


def load_zed_conf(path, width, height):
    """Left-eye model from a Stereolabs SN<serial>.conf, at one eye's width and height."""
    path = Path(path)
    parser = configparser.ConfigParser(interpolation=None)
    try:
        with path.open(encoding="utf-8") as handle:
            parser.read_file(handle)
    except (configparser.Error, UnicodeDecodeError) as error:
        raise ValueError(f"{path.name} is not a valid calibration file.") from error
    name = next((name for name in _section_order(width) if f"LEFT_CAM_{name}" in parser), None)
    if name is None:
        raise ValueError(f"{path.name} has no LEFT_CAM section.")
    if "STEREO" not in parser:
        raise ValueError(f"{path.name} has no STEREO section.")
    section = parser[f"LEFT_CAM_{name}"]
    fx, fy, cx, cy = (_number(section, key, f"LEFT_CAM_{name} {key}") for key in ("fx", "fy", "cx", "cy"))
    baseline_mm = _number(parser["STEREO"], "Baseline", "STEREO Baseline")
    section_width, section_height = ZED_SECTIONS[name]
    model = CameraModel(section_width, section_height, fx, fy, cx, cy, baseline_mm / 1000,
                        f"zed_conf:{path.name}")
    return model if (width, height) == (section_width, section_height) else model.scaled(width, height)


def nominal_zed2i(width, height, lens="2.1mm"):
    """Approximate ZED 2i model with the principal point at the image center."""
    if lens not in ZED2I_HD_FOCAL_PX:
        raise ValueError(f"Unknown ZED 2i lens {lens!r}; use one of {', '.join(ZED2I_HD_FOCAL_PX)}.")
    focal = ZED2I_HD_FOCAL_PX[lens]
    return CameraModel(1280, 720, focal, focal, 640.0, 360.0, ZED2I_BASELINE_M, "nominal").scaled(width, height)


def nominal_from_hfov(width, height, hfov_deg, baseline_m=None):
    """Pinhole model from a horizontal field of view, square pixels, centered principal point."""
    if type(hfov_deg) not in (int, float) or not 0 < hfov_deg < 180:
        raise ValueError("Horizontal field of view must be between 0 and 180 degrees.")
    fx = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
    return CameraModel(width, height, fx, fx, width / 2, height / 2, baseline_m, "nominal")
