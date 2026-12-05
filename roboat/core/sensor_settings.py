"""Versioned requests for the independent Ground Control sensor owners."""

import json
import logging
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from threading import Lock
import time


FILENAME = "sensor-settings.json"
MAX_BYTES = 16384
ZED_PROFILES = ("HD720@60", "HD720@30", "VGA@100", "VGA@60", "VGA@30", "VGA@15")
OAK_COLOR_PROFILES = ("1280x800@60", "1280x800@30", "640x400@60", "640x400@30")
OAK_DEPTH_RATES = (60, 30, 15, 5)
OAK_IMU_RATES = (400, 200, 100, 50, 25)
GPS_RATES = (10, 5, 2, 1)
ZED_IMU_DEFAULT_HZ = 20
_CAMERA_FIELDS = {"profile": ZED_PROFILES, "preview_fps": range(5, 31)}
_SCHEMA = {
    "zed1": _CAMERA_FIELDS,
    "zed2": _CAMERA_FIELDS,
    "oak_color": {"profile": OAK_COLOR_PROFILES, "preview_fps": range(5, 31)},
    "oak_depth": {"fps": OAK_DEPTH_RATES},
    "oak_imu": {"rate": OAK_IMU_RATES},
    "zed_imu": {"publish_hz": range(1, 51)},
    "gps": {"rate_hz": GPS_RATES},
}
LOG = logging.getLogger(__name__)


def default_path():
    state = os.environ.get("STATE_DIRECTORY")
    return (Path(state) if state else Path.home() / "roboat-gcs" / "config") / FILENAME


def defaults():
    return {sensor: dict.fromkeys(fields, "max") for sensor, fields in _SCHEMA.items()}


def value_or(value, default):
    return default if value == "max" else value


def validate(config):
    if not isinstance(config, dict) or config.keys() != {"version", "settings"}:
        raise ValueError("Send version and settings.")
    if type(config["version"]) is not int or config["version"] < 0:
        raise ValueError("Version must be a nonnegative integer.")
    settings = config["settings"]
    if not isinstance(settings, dict) or settings.keys() != _SCHEMA.keys():
        raise ValueError("Settings must contain all seven sensor sections.")
    for sensor, fields in _SCHEMA.items():
        values = settings[sensor]
        if not isinstance(values, dict) or values.keys() != fields.keys():
            raise ValueError(f"{sensor} needs these fields: {', '.join(fields)}.")
        for field, choices in fields.items():
            value = values[field]
            if value == "max":
                continue
            if type(value) is not type(choices[0]) or value not in choices:
                raise ValueError(f"Invalid {sensor}.{field}.")
    return config


def _unique_object(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("Sensor settings contain a duplicate field.")
    return result


def decode(payload):
    if len(payload) > MAX_BYTES:
        raise ValueError("Sensor settings exceed 16384 bytes.")
    try:
        return validate(json.loads(payload, object_pairs_hook=_unique_object))
    except RecursionError as error:
        raise ValueError("Sensor settings are nested too deeply.") from error


def _read(path):
    with path.open("rb") as stream:
        return decode(stream.read(MAX_BYTES + 1))


class SettingsConflict(Exception):
    """The submitted version is no longer current."""


class SensorSettingsStore:
    def __init__(self, path):
        self.path = Path(path)
        self._lock = Lock()

    def _current(self):
        try:
            return _read(self.path)
        except FileNotFoundError:
            return {"version": 0, "settings": defaults()}

    def load(self):
        with self._lock:
            return self._current()

    def save(self, config, *, apply=None):
        validate(config)
        with self._lock:
            previous = self._current()
            version = previous["version"]
            if config["version"] != version:
                raise SettingsConflict("Sensor settings changed elsewhere.")
            saved = {**config, "version": version + 1}
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = None
            try:
                with NamedTemporaryFile(mode="w", encoding="utf-8", dir=self.path.parent, delete=False) as stream:
                    temporary = Path(stream.name)
                    json.dump(saved, stream, indent=2, allow_nan=False)
                    stream.write("\n")
                    stream.flush()
                    os.fsync(stream.fileno())
                try:
                    if apply is not None:
                        # Keep watchers on the old version until the in-process apply succeeds.
                        apply(saved["settings"])
                    os.replace(temporary, self.path)
                except (OSError, ValueError):
                    if apply is not None:
                        try:
                            apply(previous["settings"])
                        except (OSError, ValueError):
                            LOG.exception("Could not restore sensor settings after the save failed.")
                    raise
            finally:
                if temporary is not None:
                    temporary.unlink(missing_ok=True)
            return saved


class SensorSettingsWatcher:
    """Return the last valid settings, checking for an atomic replacement once per second."""

    def __init__(self, path, *, monotonic=time.monotonic):
        self.path = Path(path) if path is not None else None
        self._monotonic = monotonic
        self._next_poll = float("-inf")
        self._signature = None
        self._error = None
        self.settings = defaults()

    def poll(self):
        now = self._monotonic()
        if self.path is None or now < self._next_poll:
            return self.settings
        self._next_poll = now + 1
        try:
            info = self.path.stat()
            signature = (info.st_mtime_ns, info.st_size, info.st_ino)
            if signature != self._signature:
                self._signature = signature
                self.settings = _read(self.path)["settings"]
                self._error = None
        except (OSError, ValueError) as error:
            # Retry transient I/O failures, and skip reparsing an unchanged invalid file.
            if isinstance(error, OSError):
                self._signature = None
            message = str(error)
            if message != self._error:
                LOG.warning("Keeping current sensor settings for %s (%s)", self.path, message)
                self._error = message
        return self.settings
