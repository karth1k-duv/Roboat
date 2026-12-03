"""Passive GCS experiment sources. They own no hardware command channels."""

from http.client import HTTPConnection, HTTPException
import json
from pathlib import Path
import shutil
import time


CAMERA_FIELDS = (
    "name", "provider", "valid", "online", "sequence", "capture_seconds", "timestamp_source",
    "age_seconds", "capture_fps", "preview_fps", "read_failures", "open_failures",
    "encode_failures", "dropped_frames", "throttled_frames", "stale", "network_address",
)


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


def poll_auxiliary(recorder, shutdown, port, *, pilot=True):
    health = SystemHealth()
    while not shutdown.is_set():
        at = time.time()
        system = health.sample(recorder.root)
        publish(recorder, "system", "orin-host", at, bool(system), {
            **system, "provenance": "measured" if system else "unavailable",
        })
        if pilot:
            pilot_observations(recorder, port)
        shutdown.wait(1)


def pilot_observations(recorder, port):
    start = time.monotonic()
    try:
        status = get_json(port, "/api/status")
    except (OSError, HTTPException, ValueError, RecursionError):
        publish(recorder, "network", "pilot-loopback", time.time(), False, {
            "provenance": "unavailable", "scope": "pilot_loopback_http",
            "reason": "Pilot status is unreachable",
        })
    else:
        at = time.time()
        publish(recorder, "network", "pilot-loopback", at, True, {
            "provenance": "measured", "scope": "pilot_loopback_http",
            "latency_ms": round((time.monotonic() - start) * 1000, 2),
        })
        if status.get("simulated") is False:
            actuator = status.get("actuator")
            publish(recorder, "safety", "pilot-state", at, True, {
                "provenance": "controller_feedback", "online": status.get("online") is True,
                "drive_armed": status.get("armed") is True, "firmware_armed": status.get("firmware_armed") is True,
                "actuator_armed": isinstance(actuator, dict) and actuator.get("armed") is True,
                "applied_left_pwm": status.get("left"), "applied_right_pwm": status.get("right"),
            })
    try:
        cameras = get_json(port, "/api/gcs/cameras").get("cameras", [])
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
        publish(recorder, "camera", name, time.time(), live, {
            **sample, "provenance": "measured" if live else "unavailable",
        })


def publish(recorder, kind, source, at, valid, sample):
    try:
        recorder.ingest_sample(kind, source, at, valid, sample)
    except (ValueError, OverflowError):
        recorder.ingest_sample(kind, "gcs-" + kind, at, False, {
            "provenance": "unavailable", "reason": "Source returned invalid diagnostics",
        })
