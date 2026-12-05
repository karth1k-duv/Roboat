"""Passive GCS experiment sources. They own no hardware command channels."""

from http.client import HTTPConnection, HTTPException
import json
import math
from pathlib import Path
import shutil
import time

from roboat.sensors.oak_imu import IMU_STALE_SECONDS
from roboat.sensors.zed_hid_imu import PILOT_PORTS


CAMERA_FIELDS = (
    "name", "provider", "valid", "online", "sequence", "capture_seconds", "timestamp_source",
    "age_seconds", "capture_fps", "preview_fps", "read_failures", "open_failures",
    "encode_failures", "dropped_frames", "throttled_frames", "stale", "network_address",
    "kind", "depth_units", "min_m", "median_m", "max_m", "center_depth_m",
    "valid_fraction", "width", "height", "rotate_180",
    "capture_profile", "usb_speed_mbps", "fallback_reason", "preview_limit_fps",
    "exported_frames", "export_skipped", "export_failures",
)


def zed_imu_status(directory, *, clock=time.time):
    """Read the two Pilot-port windows, expiring their readings like the OAK IMU."""
    ZED_POSITIONS = {1: "front", 2: "rear"}
    def finite(value):
        return type(value) in (int, float) and math.isfinite(value)

    now = clock()
    records = []
    for number, source in enumerate(PILOT_PORTS.values(), 1):
        status = {"name": f"ZED {ZED_POSITIONS.get(number, number)} IMU", "source": source, "state": "unavailable", "valid": False}
        records.append(status)
        if directory is None:
            continue
        try:
            with (directory / f"{source}-imu.json").open("rb") as stream:
                payload = stream.read(4097)
            if len(payload) > 4096:
                continue
            data = json.loads(payload)
            if (not isinstance(data, dict) or type(data.get("schema_version")) is not int
                    or data["schema_version"] != 1 or data.get("valid") is not True):
                continue
            capture = data.get("capture_seconds")
            rate, magnitude = data.get("measured_rate_hz"), data.get("acceleration_magnitude_mps2")
            gyro, temperature = data.get("angular_velocity_dps"), data.get("imu_temperature_c")
            if not all(finite(value) and value >= 0 for value in (capture, rate, magnitude)):
                continue
            if not isinstance(gyro, list) or len(gyro) != 3 or not all(map(finite, gyro)):
                continue
            if temperature is not None and not finite(temperature):
                continue
        except (OSError, ValueError, OverflowError, RecursionError):
            continue
        age = max(0, now - capture)
        status.update(capture_seconds=capture, age_seconds=age)
        publish_hz = data.get("publish_hz")
        known_rate = type(publish_hz) is int and 1 <= publish_hz <= 50
        if age > max(IMU_STALE_SECONDS, 2 / publish_hz if known_rate else 0):
            status["state"] = "stale"
        else:
            status.update(state="available", valid=True, measured_rate_hz=rate,
                          acceleration_magnitude_mps2=magnitude, angular_velocity_dps=gyro,
                          imu_temperature_c=temperature)
            if known_rate:
                status["publish_hz"] = publish_hz
    return records


def get_json(port, path):
    connection = HTTPConnection("127.0.0.1", port, timeout=0.4)
    try:
        connection.request("GET", path)
        response = connection.getresponse()
        if response.status != 200:
            raise ValueError("Pilot endpoint is unavailable.")
        data = json.loads(response.read(32769))
        if not isinstance(data, dict):
            raise ValueError("Unexpected Pilot data.")
        return data
    finally:
        connection.close()


class SystemHealth:
    """Sample Linux CPU time and memory counters without optional dependencies."""
    def __init__(self, proc=Path("/proc")):
        self.proc = proc
        self.cpu_ticks = None

    def sample(self, archive_root):
        value = {}
        try:
            with (self.proc / "stat").open(encoding="ascii") as stream:
                ticks = list(map(int, stream.readline().split()[1:9]))
            totals = sum(ticks), ticks[3] + ticks[4]
            previous, self.cpu_ticks = self.cpu_ticks, totals
            if previous and totals[0] > previous[0]:
                used = 1 - (totals[1] - previous[1]) / (totals[0] - previous[0])
                value["cpu_percent"] = max(0, min(100, round(used * 100, 1)))
        except (OSError, ValueError, IndexError):
            pass
        try:
            with (self.proc / "meminfo").open(encoding="ascii") as stream:
                memory = {
                    parts[0].rstrip(":"): int(parts[1]) * 1024
                    for line in stream
                    if (parts := line.split()) and parts[0] in ("MemTotal:", "MemAvailable:")
                }
            value.update(memory_total_bytes=memory["MemTotal"],
                         memory_available_bytes=memory["MemAvailable"])
        except (OSError, ValueError, KeyError, IndexError):
            pass
        try:
            root = next(path for path in (archive_root, *archive_root.parents) if path.exists())
            value["archive_free_bytes"] = shutil.disk_usage(root).free
        except (OSError, StopIteration):
            pass
        return value


def poll_auxiliary(recorder, shutdown, port, *, pilot=True, get=get_json,
                   clock=time.time, monotonic=time.monotonic):
    health = SystemHealth()
    sample_slow_sources = True
    period = 0.5 if pilot else 1.0
    while not shutdown.is_set():
        started = monotonic()
        if pilot:
            pilot_observations(recorder, port, get=get, clock=clock, monotonic=monotonic)
        if sample_slow_sources:
            system = health.sample(recorder.root)
            publish(recorder, "system", "orin-host", clock(), bool(system), {
                **system, "provenance": "measured" if system else "unavailable",
            })
            if pilot:
                camera_observations(recorder, port, get=get, clock=clock)
        sample_slow_sources = not pilot or not sample_slow_sources
        shutdown.wait(max(0, period - (monotonic() - started)))


def pilot_observations(recorder, port, *, get=get_json, clock=time.time, monotonic=time.monotonic):
    start = monotonic()
    try:
        get(port, "/api/status")
    except (OSError, HTTPException, ValueError, RecursionError):
        at = clock()
        publish(recorder, "network", "pilot-loopback", at, False, {
            "provenance": "unavailable", "scope": "pilot_loopback_http",
            "reason": "Pilot status is unreachable",
        })
    else:
        at = clock()
        publish(recorder, "network", "pilot-loopback", at, True, {
            "provenance": "measured", "scope": "pilot_loopback_http",
            "latency_ms": round((monotonic() - start) * 1000, 2),
        })


def camera_observations(recorder, port, *, get=get_json, clock=time.time):
    try:
        cameras = get(port, "/api/gcs/cameras").get("cameras", [])
    except (OSError, HTTPException, ValueError, RecursionError):
        return
    if not isinstance(cameras, list):
        return
    for camera in cameras[:8]:
        if not isinstance(camera, dict):
            continue
        live = camera.get("valid") is True
        name = str(camera.get("name") or "camera")[:80]
        sample = {key: camera[key] for key in CAMERA_FIELDS if key in camera}
        publish(recorder, "camera", name, clock(), live, {
            **sample, "provenance": "measured" if live else "unavailable",
        })


def publish(recorder, kind, source, at, valid, sample):
    try:
        recorder.ingest_sample(kind, source, at, valid, sample)
    except (ValueError, OverflowError):
        recorder.ingest_sample(kind, "gcs-" + kind, at, False, {
            "provenance": "unavailable", "reason": "Source returned invalid diagnostics",
        })
