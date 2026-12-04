"""Versioned sensor poses in the boat frame (X forward, Y port, Z up).

The boat-from-sensor transform maps sensor-frame points into the boat frame.
Positions are sensor housing reference points, not optical centers. Rotation
uses intrinsic Z-Y-X: Rz(yaw) @ Ry(pitch) @ Rx(roll). The four installed sensors
must be present in every config. Additional sensor IDs are allowed.
"""

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
import tempfile
import threading


DEFAULT_ACTIVE_PATH = Path.home() / "roboat-gcs" / "config" / "sensor-mounts.json"
REPO_DEFAULT = Path(__file__).resolve().parents[2] / "config" / "sensor-mounts.json"
KNOWN_SENSORS = frozenset({"zed_left", "zed_right", "oak", "gps"})
SENSOR_ID = re.compile(r"[a-z][a-z0-9_]{0,31}")


@dataclass(frozen=True)
class Mount:
    sensor_id: str
    position_m: tuple[float, float, float]
    rpy_rad: tuple[float, float, float]


@dataclass(frozen=True)
class MountConfig:
    version: int
    name: str
    frame: dict
    mounts: dict[str, Mount]


def inches_to_meters(x):
    return x * 0.0254


def degrees_to_radians(x):
    return math.radians(x)


def rotation_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def transform_matrix(mount):
    """Map sensor-frame points into the boat frame with Rz(yaw) @ Ry(pitch) @ Rx(roll).

    The rotation uses intrinsic Z-Y-X angles in radians. The translation is
    the sensor housing reference point in boat-frame meters.
    """
    return tuple(
        (*row, offset) for row, offset in zip(rotation_matrix(*mount.rpy_rad), mount.position_m)
    ) + ((0.0, 0.0, 0.0, 1.0),)


def transform_point(mount_or_matrix, point):
    matrix = transform_matrix(mount_or_matrix) if isinstance(mount_or_matrix, Mount) else mount_or_matrix
    x, y, z = point
    return tuple(a * x + b * y + c * z + offset for a, b, c, offset in matrix[:3])


def inverse_transform_matrix(mount_or_matrix):
    """Return the sensor-from-boat transform using R transpose and -R transpose t."""
    matrix = transform_matrix(mount_or_matrix) if isinstance(mount_or_matrix, Mount) else mount_or_matrix
    rotation = tuple(zip(*(row[:3] for row in matrix[:3])))
    offset = tuple(row[3] for row in matrix[:3])
    return tuple(
        (*row, -sum(axis * distance for axis, distance in zip(row, offset))) for row in rotation
    ) + ((0.0, 0.0, 0.0, 1.0),)


def _triplet(values, label, limit):
    if not isinstance(values, list) or len(values) != 3:
        raise ValueError(f"{label} must be a list of three numbers.")
    for value in values:
        if type(value) not in (int, float) or (isinstance(value, float) and not math.isfinite(value)):
            raise ValueError(f"{label} must contain finite numbers.")
        if not -limit <= value <= limit:
            raise ValueError(f"{label} values must be between {-limit} and {limit}.")
    return tuple(float(value) for value in values)


def validate_config(config):
    """Validate a decoded JSON object and return its geometry in meters and radians."""
    if not isinstance(config, dict):
        raise ValueError("Sensor mounts must be a JSON object.")
    version = config.get("version")
    if type(version) is not int or version <= 0:
        raise ValueError("Version must be a positive integer.")
    name = config.get("name")
    if not isinstance(name, str) or not name.strip() or len(name) > 80:
        raise ValueError("Name must be non-empty and at most 80 characters.")
    frame = config.get("frame", {})
    if not isinstance(frame, dict):
        raise ValueError("Frame must be an object.")
    sensors = config.get("sensors")
    if not isinstance(sensors, dict) or not 1 <= len(sensors) <= 32:
        raise ValueError("Sensors must be an object with 1 to 32 entries.")
    mounts = {}
    for sensor_id, sensor in sensors.items():
        if not isinstance(sensor_id, str) or SENSOR_ID.fullmatch(sensor_id) is None:
            raise ValueError("Sensor IDs must start with a lowercase letter and use up to 32 lowercase letters, digits, or underscores.")
        if not isinstance(sensor, dict) or set(sensor) != {"position_m", "rpy_deg"}:
            raise ValueError(f"{sensor_id} must have exactly position_m and rpy_deg.")
        position = _triplet(sensor["position_m"], f"{sensor_id} position_m", 10)
        angles = _triplet(sensor["rpy_deg"], f"{sensor_id} rpy_deg", 360)
        mounts[sensor_id] = Mount(sensor_id, position, tuple(map(degrees_to_radians, angles)))
    missing = KNOWN_SENSORS - mounts.keys()
    if missing:
        raise ValueError(f"Missing required sensors: {', '.join(sorted(missing))}.")
    return MountConfig(version, name, frame.copy(), mounts)


def _read_config(path):
    try:
        with path.open(encoding="utf-8") as handle:
            config = json.load(handle)
        # Frame metadata and any extra top-level data also have to be valid JSON.
        json.dumps(config, allow_nan=False)
    except (ValueError, RecursionError) as error:
        raise ValueError("Sensor mount file must contain valid JSON.") from error
    return config


def load_config(path):
    """Load and validate a JSON file as a MountConfig."""
    return validate_config(_read_config(path))


def _write_atomic(path, contents):
    temporary_path = None
    try:
        with tempfile.NamedTemporaryFile(delete=False, dir=path.parent) as handle:
            temporary_path = Path(handle.name)
            handle.write(contents)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary_path, path)
    finally:
        if temporary_path is not None:
            temporary_path.unlink(missing_ok=True)


class MountConflict(Exception):
    """The submitted version is no longer current."""


class MountStore:
    def __init__(self, active_path: Path, fallback_path: Path):
        self.active_path = active_path
        self.fallback_path = fallback_path
        self._lock = threading.Lock()

    def _current(self):
        try:
            config, source = _read_config(self.active_path), "active"
        except FileNotFoundError:
            config, source = _read_config(self.fallback_path), "default"
        validate_config(config)
        return config, source

    def _state(self, config, source):
        return {**config, "source": source, "versions": self.versions()}

    def load(self):
        with self._lock:
            config, source = self._current()
            return self._state(config, source)

    def versions(self):
        pattern = re.compile(rf"{re.escape(self.active_path.stem)}\.v([0-9]+)\.json")
        versions = set()
        try:
            for path in self.active_path.parent.iterdir():
                match = pattern.fullmatch(path.name)
                if match and path.is_file():
                    versions.add(int(match[1]))
        except FileNotFoundError:
            pass
        return sorted(versions)

    def _archive(self, version, source_path):
        archive = self.active_path.with_name(f"{self.active_path.stem}.v{version}.json")
        if not archive.exists():
            _write_atomic(archive, source_path.read_bytes())

    def save(self, new_config_dict):
        if not isinstance(new_config_dict, dict):
            raise ValueError("Sensor mounts must be a JSON object.")
        with self._lock:
            current, source = self._current()
            version = current["version"]
            config = {key: new_config_dict[key] for key in ("version", "name", "frame", "sensors")
                      if key in new_config_dict}
            config.setdefault("version", version)
            config.setdefault("frame", {})
            validate_config(config)
            if config["version"] != version:
                raise MountConflict("Positions changed elsewhere.")
            config["version"] = version + 1
            try:
                contents = json.dumps(config, indent=2, allow_nan=False) + "\n"
            except (TypeError, RecursionError) as error:
                raise ValueError("Sensor mounts must contain valid JSON data.") from error

            self.active_path.parent.mkdir(parents=True, exist_ok=True)
            source_path = self.active_path if source == "active" else self.fallback_path
            self._archive(version, source_path)
            _write_atomic(self.active_path, contents.encode("utf-8"))
            return self._state(config, "active")
