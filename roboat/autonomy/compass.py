"""Tilt-compensated magnetometer heading for the ZED 2i, with calibration and GPS alignment.

The sensor axes, mount yaw and magnetic declination are not assumed. A slow 360 degree spin
fits hard- and soft-iron corrections and, by comparing against the gyro, the turn direction.
The fixed offset to true heading is then learned from GPS course while driving straight.
"""

from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
import tempfile

MIN_SAMPLES = 100
MIN_COVERAGE_DEG = 300.0
ALIGN_MIN_SPEED_MPS = 0.8
ALIGN_MAX_YAW_DPS = 5.0
ALIGN_GAIN = 0.05
ALIGN_REQUIRED = 20
MAX_HEADING_AGE_S = 0.5
RECALIBRATE_REASON = "Saved magnetometer calibration is invalid. Recalibrate in Settings."


def _finite3(values):
    return (isinstance(values, (list, tuple)) and len(values) == 3
            and all(type(v) in (int, float) and -1e6 <= v <= 1e6 for v in values))


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _unit(v):
    norm = math.sqrt(_dot(v, v))
    return None if norm < 1e-9 else tuple(x / norm for x in v)


def raw_heading(mag, accel, reference_axis=None):
    """Degrees clockwise (seen from above) from magnetic north to a fixed sensor axis."""
    if not (_finite3(mag) and _finite3(accel)):
        return None
    up = _unit(accel)  # At rest the accelerometer reads the upward reaction to gravity.
    if up is None:
        return None
    axes = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    # A fixed calibrated axis; re-choosing it per sample can jump 90 degrees with slight tilt.
    reference = axes[reference_axis] if reference_axis is not None else min(axes, key=lambda axis: abs(_dot(axis, up)))
    if abs(_dot(reference, up)) > 0.9:
        return None
    forward = _unit(tuple(r - _dot(reference, up) * u for r, u in zip(reference, up)))
    north = _unit(tuple(m - _dot(mag, up) * u for m, u in zip(mag, up)))
    if forward is None or north is None:
        return None
    return math.degrees(math.atan2(_dot(up, _cross(forward, north)), _dot(north, forward))) % 360


@dataclass
class Calibration:
    offset_ut: list
    scale: list
    mirror: bool
    coverage_deg: float
    samples: int
    created_seconds: float
    alignment_deg: float | None = None
    alignment_updates: int = 0
    reference_axis: int | None = None
    source: str | None = None

    @property
    def aligned(self):
        return self.alignment_deg is not None and self.alignment_updates >= ALIGN_REQUIRED

    def corrected(self, mag):
        return [(m - o) * s for m, o, s in zip(mag, self.offset_ut, self.scale)]

    def sensor_heading(self, mag, accel):
        heading = raw_heading(self.corrected(mag), accel, self.reference_axis) if _finite3(mag) else None
        if heading is None:
            return None
        return (-heading if self.mirror else heading) % 360

    def heading(self, mag, accel):
        """True heading in degrees once aligned to GPS course, else None."""
        heading = self.sensor_heading(mag, accel)
        if heading is None or not self.aligned:
            return None
        return (heading + self.alignment_deg) % 360

    def align(self, mag, accel, course_deg):
        heading = self.sensor_heading(mag, accel)
        if heading is None or not math.isfinite(course_deg):
            return False
        error = math.remainder(course_deg - heading, 360)
        if self.alignment_deg is None:
            self.alignment_deg = error % 360
        else:
            step = math.remainder(error - self.alignment_deg, 360)
            self.alignment_deg = (self.alignment_deg + ALIGN_GAIN * step) % 360
        self.alignment_updates += 1
        return True


def fit(samples, now, source=None):
    """Fit a calibration from (time, mag_ut, accel_mps2, yaw_rate_dps) samples of a slow spin."""
    usable = [s for s in samples if _finite3(s[1]) and _finite3(s[2])]
    if len(usable) < MIN_SAMPLES:
        raise ValueError(f"Only {len(usable)} magnetometer samples; spin slowly for the full minute.")
    lows = [min(s[1][i] for s in usable) for i in range(3)]
    highs = [max(s[1][i] for s in usable) for i in range(3)]
    radii = [(h - l) / 2 for h, l in zip(highs, lows)]
    gravity = [sum(s[2][i] for s in usable) / len(usable) for i in range(3)]
    vertical = max(range(3), key=lambda i: abs(gravity[i]))
    horizontal = [radii[i] for i in range(3) if i != vertical]
    if min(horizontal) <= 1.0:
        raise ValueError("The magnetometer barely changed; turn the boat a full circle.")
    mean_radius = sum(horizontal) / len(horizontal)
    calibration = Calibration(
        offset_ut=[(h + l) / 2 for h, l in zip(highs, lows)],
        # A flat spin barely moves the vertical axis; scaling it would amplify noise and tilt.
        scale=[1.0 if i == vertical else mean_radius / r for i, r in enumerate(radii)],
        mirror=False, coverage_deg=0.0, samples=len(usable), created_seconds=now,
        reference_axis=min((i for i in range(3) if i != vertical), key=lambda i: abs(gravity[i])),
        source=source)
    headings, gyro_turn, previous_time = [], 0.0, None
    for time_s, mag, accel, yaw in usable:
        heading = calibration.sensor_heading(mag, accel)
        if heading is None:
            continue
        if headings:
            heading = headings[-1] + math.remainder(heading - headings[-1], 360)
        headings.append(heading)
        if previous_time is not None and isinstance(yaw, (int, float)) and math.isfinite(yaw):
            gyro_turn += -yaw * (time_s - previous_time)  # Gyro yaw is positive about up (counter-clockwise).
        previous_time = time_s
    coverage = max(headings) - min(headings) if headings else 0.0
    if coverage < MIN_COVERAGE_DEG:
        raise ValueError(f"Heading only covered {coverage:.0f} degrees; turn a full circle (at least 300).")
    mag_turn = headings[-1] - headings[0]
    calibration.mirror = abs(gyro_turn) > 90 and mag_turn * gyro_turn < 0
    calibration.coverage_deg = round(coverage, 1)
    return calibration


def load(path):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        if (not isinstance(data["source"], str) or not data["source"].strip()
                or type(data["reference_axis"]) is not int or not 0 <= data["reference_axis"] <= 2):
            return None
        calibration = Calibration(**{key: data[key] for key in Calibration.__dataclass_fields__ if key in data})
        if (not _finite3(calibration.offset_ut) or not _finite3(calibration.scale)
                or min(calibration.scale) <= 0 or type(calibration.mirror) is not bool
                or type(calibration.alignment_updates) is not int or calibration.alignment_updates < 0
                or (calibration.alignment_deg is not None and (
                    type(calibration.alignment_deg) not in (int, float)
                    or not 0 <= calibration.alignment_deg < 360))):
            return None
        return calibration
    except (OSError, ValueError, TypeError, KeyError, RecursionError):
        return None


def save(path, calibration):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            json.dump(asdict(calibration), stream, indent=2)
            stream.write("\n")
        os.replace(temporary, path)
    finally:
        Path(temporary).unlink(missing_ok=True)
