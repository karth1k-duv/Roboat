"""Read the standalone OAK preview's atomically replaced IMU observations."""

import json
import math
from pathlib import Path
from threading import Event
import time


MAX_BYTES = 8192
IMU_STALE_SECONDS = 1.0
VECTORS = ("acceleration_mps2", "angular_velocity_dps")
FIELDS = (*VECTORS, "yaw_rate_dps", "yaw_reference", "frame", "mount_rotation_deg",
          "acceleration_includes_gravity", "sample_count", "device_id", "time_source")
DIAGNOSTICS = ("acceleration_magnitude_mps2", "measured_rate_hz", "requested_rate_hz",
               "report_types", "fallback_reason")


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _number(parse, text):
    value = parse(text)
    if not _finite(value):
        raise ValueError("Non-finite number")
    return value


def _read_sample(path):
    with path.open("rb") as stream:
        payload = stream.read(MAX_BYTES + 1)
    if len(payload) > MAX_BYTES:
        raise ValueError(f"File exceeds {MAX_BYTES} bytes")
    sample = json.loads(payload, parse_float=lambda text: _number(float, text),
                        parse_int=lambda text: _number(int, text),
                        parse_constant=lambda text: _number(float, text))
    if (not isinstance(sample, dict) or type(sample.get("schema_version")) is not int
            or sample["schema_version"] != 1):
        raise ValueError("Expected an object with schema_version 1")
    capture = sample.get("capture_seconds")
    if not _finite(capture) or capture < 0:
        raise ValueError("Invalid capture_seconds")
    for field in VECTORS:
        vector = sample.get(field)
        if vector is not None and (
            not isinstance(vector, list) or len(vector) != 3 or not all(map(_finite, vector))
        ):
            raise ValueError(f"{field} must contain three finite numbers or be null")
    yaw = sample.get("yaw_rate_dps")
    if yaw is not None and not _finite(yaw):
        raise ValueError("yaw_rate_dps must be a finite number or null")
    data = {field: sample.get(field) for field in FIELDS}
    data.update({field: sample[field] for field in DIAGNOSTICS if field in sample})
    return capture, {"status": "sampling", **data}


def iter_oak_imu(path, shutdown=None, *, poll_seconds=0.1, stale_seconds=IMU_STALE_SECONDS,
                 heartbeat_seconds=0.5, clock=time.time):
    """Yield new OAK windows and timestamped diagnostics until shutdown."""
    path = Path(path)
    done = Event() if shutdown is None else shutdown
    last_capture = None
    previous_error = None
    last_invalid = None
    while not done.is_set():
        now = clock()
        error = None
        try:
            capture, data = _read_sample(path)
        except FileNotFoundError:
            error = "file_missing", f"No OAK IMU file at {path}; start oak_preview with --imu-output."
        except OSError as exc:
            error = "file_unreadable", f"Could not read OAK IMU file at {path}: {exc}"
        except (ValueError, OverflowError, RecursionError) as exc:
            error = "malformed", f"Malformed OAK IMU file: {exc}"
        else:
            age = now - capture
            if age > stale_seconds:
                error = "stale", f"OAK IMU file is {age:.2f} s old."
            # Accept only newer windows; a large backward step means the host clock was reset.
            elif last_capture is None or capture > last_capture or capture < last_capture - stale_seconds:
                last_capture = capture
                yield capture, True, data
        if error is not None:
            status, reason = error
            key = (status, None if status == "stale" else reason)
            if key != previous_error or now < last_invalid or now - last_invalid >= heartbeat_seconds:
                last_invalid = now
                yield now, False, {"status": status, "reason": reason}
            previous_error = key
        else:
            previous_error = None
        done.wait(poll_seconds)
