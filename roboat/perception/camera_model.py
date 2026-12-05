"""Pinhole camera models from ZED factory calibration or nominal lens data.

Intrinsics follow OpenCV: x right, y down, z forward. CameraModel is a plain
pinhole. The full ZED stereo calibration (both eyes, lens distortion, and the
rotation and translation between the eyes) is a StereoCalibration; the
stereo ranging in roboat.perception.stereo rectifies with it. Scaling a
calibration to a resolution it was not made for is an approximation.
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


def _optional(section, keys, label):
    """The first of keys present in section as a finite number, else 0.0 (as Stereolabs' reader defaults)."""
    for key in keys:
        if key in section:
            return _number(section, key, f"{label} {key}")
    return 0.0


@dataclass(frozen=True)
class StereoCalibration:
    """Both ZED eyes at one eye resolution, in OpenCV stereo conventions.

    A point X_left in the left optical frame is X_right = R X_left + T in the
    right one, with R = Rodrigues(rotation_vector) and T = translation_m
    (cv2.stereoCalibrate / cv2.stereoRectify conventions). Distortion is
    OpenCV's (k1, k2, p1, p2, k3) for each eye; it does not change with scale.
    """

    left: CameraModel
    right: CameraModel
    left_distortion: tuple[float, float, float, float, float]
    right_distortion: tuple[float, float, float, float, float]
    rotation_vector: tuple[float, float, float]
    translation_m: tuple[float, float, float]
    source: str


def _read_conf(path):
    path = Path(path)
    parser = configparser.ConfigParser(interpolation=None)
    try:
        with path.open(encoding="utf-8") as handle:
            parser.read_file(handle)
    except (configparser.Error, UnicodeDecodeError) as error:
        raise ValueError(f"{path.name} is not a valid calibration file.") from error
    if "STEREO" not in parser:
        raise ValueError(f"{path.name} has no STEREO section.")
    return path, parser


def _eye(parser, path, side, name, width, height, baseline_m):
    """(model scaled to width x height, distortion) for one eye's <side>_CAM_<name> section."""
    label = f"{side}_CAM_{name}"
    if label not in parser:
        raise ValueError(f"{path.name} has no {label} section.")
    section = parser[label]
    fx, fy, cx, cy = (_number(section, key, f"{label} {key}") for key in ("fx", "fy", "cx", "cy"))
    distortion = tuple(_optional(section, (key,), label) for key in ("k1", "k2", "p1", "p2", "k3"))
    section_width, section_height = ZED_SECTIONS[name]
    model = CameraModel(section_width, section_height, fx, fy, cx, cy, baseline_m, f"zed_conf:{path.name}")
    if (width, height) != (section_width, section_height):
        model = model.scaled(width, height)
    return model, distortion


def _left_section(parser, path, width):
    name = next((name for name in _section_order(width) if f"LEFT_CAM_{name}" in parser), None)
    if name is None:
        raise ValueError(f"{path.name} has no LEFT_CAM section.")
    return name


def load_zed_conf(path, width, height):
    """Left-eye pinhole model from a Stereolabs SN<serial>.conf, at one eye's width and height."""
    path, parser = _read_conf(path)
    name = _left_section(parser, path, width)
    baseline_mm = _number(parser["STEREO"], "Baseline", "STEREO Baseline")
    return _eye(parser, path, "LEFT", name, width, height, baseline_mm / 1000)[0]


def load_zed_stereo_conf(path, width, height):
    """Both eyes and the stereo extrinsics from a Stereolabs SN<serial>.conf, at one eye's size.

    Key meanings follow Stereolabs' own code, which writes this file from an
    OpenCV stereoCalibrate result (zed-opencv-calibration,
    stereo_calibration/src/opencv_calibration.cpp, StereoCalib::saveCalibZED:
    "Baseline = -T[0]", "TY = T[1]", "TZ = T[2]", RX_/CV_/RZ_<res> = Rodrigues
    vector components 0/1/2 of R; T in millimeters). zed-open-capture
    (examples/include/calibration.hpp, initCalibration) reads it with
    R = cv::Rodrigues(RX, CV, RZ) but passes T = (+Baseline, TY, TZ), so only
    the writer fixes the sign; distortion k1 k2 p1 p2 k3 comes from
    <side>_CAM_<res>, missing values default to 0. Here T = (-Baseline, TY, TZ)
    mm and R = Rodrigues(RX, CV, RZ). TY and TZ are read from TY_<res>/TZ_<res>
    when present, else TY/TZ.

    Unverified on a factory file: whether factory calibrations use the same
    rotation convention. Row agreement cannot detect a wrong reading (CV is a
    yaw), so accept it only after tape-measured ranges at two or more distances.
    """
    path, parser = _read_conf(path)
    name = _left_section(parser, path, width)
    stereo = parser["STEREO"]
    baseline_mm = _number(stereo, "Baseline", "STEREO Baseline")
    _check_positive(baseline_mm, "STEREO Baseline")
    ty_mm = _optional(stereo, (f"TY_{name}", "TY"), "STEREO")
    tz_mm = _optional(stereo, (f"TZ_{name}", "TZ"), "STEREO")
    rotation = tuple(_optional(stereo, (f"{key}_{name}",), "STEREO") for key in ("RX", "CV", "RZ"))
    left, left_distortion = _eye(parser, path, "LEFT", name, width, height, baseline_mm / 1000)
    right, right_distortion = _eye(parser, path, "RIGHT", name, width, height, baseline_mm / 1000)
    return StereoCalibration(left, right, left_distortion, right_distortion, rotation,
                             (-baseline_mm / 1000, ty_mm / 1000, tz_mm / 1000), f"zed_conf:{path.name}")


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
