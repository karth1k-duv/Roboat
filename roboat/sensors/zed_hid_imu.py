"""Publish ZED 2i IMU windows from Linux hidraw alongside V4L2 video.

Report layout, scales, and feature commands follow Stereolabs zed-open-capture
(MIT License, Copyright (c) 2021 Stereolabs).
https://github.com/stereolabs/zed-open-capture
"""

import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
from dataclasses import dataclass
from itertools import count
import json
import logging
import math
import os
from pathlib import Path
import re
import select
import signal
from statistics import fmean
from struct import Struct
from tempfile import NamedTemporaryFile
from threading import Event
import time
from uuid import uuid4

from roboat.core.sensor_settings import SensorSettingsWatcher, ZED_IMU_DEFAULT_HZ, value_or


LOG = logging.getLogger(__name__)
HID_ID = "0003:00002B03:0000F881"
# Each ZED 2i has an internal USB hub: video on port <hub>.1 (Pilot's V4L2 by-path
# ports 2.1 and 4.1.1) and this HID interface on <hub>.2. Name cameras by the hub port.
PILOT_PORTS = {"2": "zed1", "4.1": "zed2"}
PILOT_CONTROLLER = "3610000.usb"
WINDOW_SECONDS = 1 / ZED_IMU_DEFAULT_HZ
YAW_PUBLISH_PERIOD_S = 0.05
KEEPALIVE_SECONDS = 1.0
STREAM_TIMEOUT = 2.0
RAW_DATA = Struct("<BBQ6hBBIhB3hBIBIBhIIhh")
ACC_SCALE = 9.8189 * 8 / 32768
GYRO_SCALE = 1000 / 32768
TEMP_NOT_VALID = -27315
STREAM_STATUS = 0x32
KEEPALIVE = bytes((0x21, 0xF2))


def parse_report(report, *, firmware_release=None):
    """Decode one packed RawData report, accepting up to two padding bytes."""
    if not RAW_DATA.size <= len(report) <= 64 or report[0] != 0x01:
        return None
    (_, imu_old, ticks, gx, gy, gz, ax, ay, az, frame_sync, sync_capabilities,
     frame_count, imu_temp, mag_valid, mx, my, mz, moving, moving_count,
     falling, falling_count, env_valid, temp, pressure, humidity, left, right) = RAW_DATA.unpack_from(report)
    valid = imu_old != 1

    def temperature(raw):
        return None if raw == TEMP_NOT_VALID else raw * 0.01

    data = {
        "valid": valid, "imu_not_valid": imu_old,
        # TS_SCALE is 39062.5 ns per tick (25.6 kHz). Round to integer nanoseconds.
        "device_timestamp_ticks": ticks, "device_timestamp_ns": (ticks * 78125 + 1) // 2,
        "acceleration_mps2": [axis * ACC_SCALE for axis in (ax, ay, az)] if valid else None,
        "angular_velocity_dps": [axis * GYRO_SCALE for axis in (gx, gy, gz)] if valid else None,
        "imu_temperature_c": temperature(imu_temp) if valid else None,
        "frame_sync": frame_sync, "sync_capabilities": sync_capabilities, "frame_sync_count": frame_count,
        "camera_moving": moving, "camera_moving_count": moving_count,
        "camera_falling": falling, "camera_falling_count": falling_count,
        "mag_valid": mag_valid, "env_valid": env_valid,
        "camera_left_temperature_c": temperature(left), "camera_right_temperature_c": temperature(right),
    }
    if mag_valid > 1:
        data["magnetometer_ut"] = [axis / 16 for axis in (mx, my, mz)]
    if env_valid > 1:
        data["temperature_c"] = temperature(temp)
        if firmware_release is None:
            data.update(pressure_raw=pressure, humidity_raw=humidity,
                        environment_scale_note="Firmware release unavailable. Pressure and humidity scales are unverified.")
        else:
            modern = firmware_release >= 0x0309
            data.update(pressure_hpa=pressure * (0.0001 if modern else 0.01),
                        humidity_percent=humidity * (0.01 if modern else 1 / 1024))
    return data


@dataclass(frozen=True)
class Device:
    source: str
    node: Path
    hid_link: Path
    hid_path: Path
    usb_address: str
    port: str
    serial: str | None
    firmware_release: int | None = None


def discover_devices(sysfs=Path("/sys/class/hidraw"), dev_dir=Path("/dev")):
    """Identify ZED 2i hidraw interfaces and name them by USB topology."""
    devices = {}
    candidates = []
    for entry in sysfs.glob("hidraw*"):
        hid_link = entry / "device"
        try:
            hid_path = hid_link.resolve(strict=True)
            uevent = (hid_path / "uevent").read_text(encoding="utf-8")
        except (OSError, ValueError):
            continue  # A USB device can disappear while walking sysfs.
        if f"HID_ID={HID_ID}" not in uevent.splitlines():
            continue
        usb = next((parent for parent in hid_path.parents if re.fullmatch(r"\d+-\d+(?:\.\d+)*", parent.name)), None)
        if usb is None:
            continue
        serial = None
        with suppress(OSError, ValueError):
            serial = (usb / "serial").read_text(encoding="utf-8").strip() or None
        firmware_release = None
        with suppress(OSError, ValueError):
            # hidapi exposes this same sysfs attribute as release_number.
            release = int((usb / "bcdDevice").read_text(encoding="ascii"), 16)
            if 0 < release <= 0xFFFF:
                firmware_release = release
        port = usb.name.split("-", 1)[1]
        on_pilot_bus = any(parent.name == PILOT_CONTROLLER for parent in usb.parents)
        candidates.append((not on_pilot_bus, usb.name, entry.name, port, serial, firmware_release, hid_link, hid_path))
    for _, address, node, port, serial, firmware_release, hid_link, hid_path in sorted(candidates):
        source = PILOT_PORTS.get(port.rpartition(".")[0])
        if source is None or source in devices:
            source = f"zed-usb-{address}"
        devices[source] = Device(source, dev_dir / node, hid_link, hid_path, address, port, serial, firmware_release)
    return devices


def feature_ioctl(length, *, get=False):
    """HIDIOCSFEATURE / HIDIOCGFEATURE on Linux with the generic ioctl encoding."""
    return (3 << 30) | (length << 16) | (ord("H") << 8) | (0x07 if get else 0x06)


class ImuWindow:
    """Aggregate unique valid reports over host monotonic time."""

    def __init__(self, started):
        self.started = started
        self.interval = WINDOW_SECONDS
        self.last_ticks = None
        self.samples = []
        self.diagnostics = {}
        self.new_readings = {}
        self.capture_seconds = None
        self.yaw_samples = deque(maxlen=768)
        self.yaw_sequence = 0
        self.yaw_magnetometer = None

    @property
    def deadline(self):
        return self.started + self.interval

    def add(self, report, received):
        self.diagnostics = {key: report[key] for key in (
            "frame_sync", "sync_capabilities", "frame_sync_count", "camera_moving", "camera_moving_count",
            "camera_falling", "camera_falling_count", "camera_left_temperature_c", "camera_right_temperature_c",
        )}
        for field in ("magnetometer_ut", "temperature_c", "pressure_hpa", "humidity_percent",
                      "pressure_raw", "humidity_raw", "environment_scale_note"):
            if field in report:
                self.new_readings[field] = report[field]
        ticks = report["device_timestamp_ticks"]
        if not report["valid"] or ticks == self.last_ticks:
            return False
        self.last_ticks = ticks
        self.samples.append(report)
        self.capture_seconds = received
        acceleration = report["acceleration_mps2"]
        magnitude = math.hypot(*acceleration)
        yaw = (sum(a * g for a, g in zip(acceleration, report["angular_velocity_dps"])) / magnitude
               if 7 <= magnitude <= 12.5 else None)
        self.yaw_sequence += 1
        self.yaw_samples.append((self.yaw_sequence, received, report["device_timestamp_ns"], yaw))
        if "magnetometer_ut" in report:
            self.yaw_magnetometer = (self.yaw_sequence, received, report["magnetometer_ut"], acceleration)
        while self.yaw_samples[0][1] < received - 0.65:
            self.yaw_samples.popleft()
        return True

    def take(self, now):
        if now < self.deadline:
            return None
        elapsed = now - self.started
        self.started = now
        samples, self.samples = self.samples, []
        diagnostics, self.diagnostics = self.diagnostics, {}
        new_readings, self.new_readings = self.new_readings, {}
        if not samples:
            return None
        acceleration = list(map(fmean, zip(*(sample["acceleration_mps2"] for sample in samples))))
        gyro = list(map(fmean, zip(*(sample["angular_velocity_dps"] for sample in samples))))
        magnitude = math.hypot(*acceleration)
        # As in the OAK publisher, project onto estimated up only near 1 g.
        yaw = sum(a * g for a, g in zip(acceleration, gyro)) / magnitude if 7 <= magnitude <= 12.5 else None
        temperatures = [sample["imu_temperature_c"] for sample in samples if sample["imu_temperature_c"] is not None]
        return {
            "schema_version": 1, "valid": True,
            "capture_seconds": self.capture_seconds, "time_source": "host_receive",
            "device_timestamp_ticks": samples[-1]["device_timestamp_ticks"],
            "device_timestamp_ns": samples[-1]["device_timestamp_ns"],
            "window_seconds": elapsed, "sample_count": len(samples), "measured_rate_hz": len(samples) / elapsed,
            "acceleration_mps2": acceleration, "acceleration_magnitude_mps2": magnitude,
            "angular_velocity_dps": gyro, "imu_temperature_c": fmean(temperatures) if temperatures else None,
            "frame": "zed_hid_imu_sensor", "acceleration_includes_gravity": True,
            "yaw_rate_dps": yaw, "yaw_reference": "gravity_aligned_up",
            **diagnostics, **new_readings,
        }


def write_snapshot(path, sample):
    # Closing the temporary file flushes it. These replaceable live readings
    # do not need a disk sync for every window.
    temporary = None
    try:
        with NamedTemporaryFile(mode="w", encoding="utf-8", prefix=f".{path.name}.", dir=path.parent,
                                delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(sample, stream, allow_nan=False, separators=(",", ":"))
        os.replace(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def collect_windows(fd, shutdown, publish, ioctl, *, firmware_release=None, monotonic=time.monotonic, clock=time.time,
                    read=os.read, poll_factory=None, publish_rate=lambda: ZED_IMU_DEFAULT_HZ,
                    publish_yaw=None):
    """Drain input reports as they arrive, with separate publication and ping deadlines."""
    poll = (poll_factory or select.poll)()
    poll_in = 0x0001  # Linux POLLIN, also used by the offline fake poll.
    poll.register(fd, poll_in)
    started = monotonic()
    window = ImuWindow(started)
    next_ping = started + KEEPALIVE_SECONDS
    next_yaw = started + YAW_PUBLISH_PERIOD_S
    last_yaw_sequence = 0
    last_fresh = started
    while not shutdown.is_set():
        now = monotonic()
        rate = publish_rate()
        window.interval = 1 / rate
        sample = window.take(now)
        if sample is not None:
            publish({**sample, "publish_hz": rate})
        if publish_yaw is not None and now >= next_yaw:
            next_yaw = now + YAW_PUBLISH_PERIOD_S
            if window.yaw_sequence > last_yaw_sequence:
                publish_yaw(list(window.yaw_samples), window.yaw_magnetometer)
                last_yaw_sequence = window.yaw_sequence
        if now - last_fresh >= STREAM_TIMEOUT:
            status = bytearray([STREAM_STATUS]) + bytearray(64)
            detail = "stream status unavailable"
            with suppress(OSError):
                size = ioctl(fd, feature_ioctl(len(status), get=True), status)
                if size >= 2 and status[0] == STREAM_STATUS:
                    detail = f"stream status {status[1]}"
            raise OSError(f"No fresh IMU reports ({detail})")
        if now >= next_ping:
            ioctl(fd, feature_ioctl(len(KEEPALIVE)), KEEPALIVE)
            next_ping = now + KEEPALIVE_SECONDS
        timeout = min(window.deadline, next_ping, last_fresh + STREAM_TIMEOUT) - monotonic()
        if publish_yaw is not None:
            timeout = min(timeout, next_yaw - monotonic())
        events = poll.poll(max(0, math.ceil(timeout * 1000)))
        if not events:
            continue
        if events[0][1] & ~poll_in:
            raise OSError("HID device disconnected")
        try:
            raw = read(fd, 64)
        except BlockingIOError:
            continue
        if not raw:
            raise OSError("HID device closed")
        received = clock()
        report = parse_report(raw, firmware_release=firmware_release)
        if report is not None and window.add(report, received):
            last_fresh = monotonic()


def read_device(device, shutdown, publish, **options):
    from fcntl import ioctl

    fd = os.open(device.node, os.O_RDWR | os.O_NONBLOCK)
    try:
        if device.hid_link.resolve(strict=True) != device.hid_path:
            raise OSError("HID device changed while opening")
        request = feature_ioctl(2)
        ioctl(fd, request, bytes((STREAM_STATUS, 1)))
        try:
            collect_windows(fd, shutdown, publish, ioctl, firmware_release=device.firmware_release, **options)
        finally:
            with suppress(OSError):
                ioctl(fd, request, bytes((STREAM_STATUS, 0)))
    finally:
        os.close(fd)


def run(output_dir, shutdown, *, revision, discover=discover_devices, reader=read_device, sensor_settings=None):
    """Discover once a second, with an independent reader for each connected ZED."""
    output_dir.mkdir(parents=True, exist_ok=True)
    workers = {}
    sequences = {}
    states = {}
    watcher = SensorSettingsWatcher(sensor_settings)

    def publish_rate():
        return value_or(watcher.settings["zed_imu"]["publish_hz"], ZED_IMU_DEFAULT_HZ)

    def state(source, value, detail):
        if states.get(source) != value:
            states[source] = value
            LOG.info("%s IMU %s: %s", source, value, detail)

    def capture(device, sequence):
        path = output_dir / f"{device.source}-imu.json"
        yaw_path = output_dir / f"{device.source}-yaw.json"
        stream_id = uuid4().hex
        release = device.firmware_release
        firmware = None if release is None else f"{release >> 8}.{release & 0xFF}"

        def publish(sample):
            write_snapshot(path, {
                **sample, "source": device.source, "sequence": next(sequence), "revision": revision,
                "device": str(device.node), "port": device.port, "usb_address": device.usb_address,
                "serial_number": device.serial, "firmware_version": firmware,
            })
            state(device.source, "streaming", f"{device.node}, USB port {device.port}")

        def publish_yaw(samples, magnetometer):
            write_snapshot(yaw_path, {
                "schema_version": 1, "stream_id": stream_id, "source": device.source,
                "revision": revision, "serial_number": device.serial, "samples": samples,
                "magnetometer": magnetometer,
            })

        try:
            options = {"publish_rate": publish_rate} if sensor_settings is not None else {}
            if reader is read_device:
                options["publish_yaw"] = publish_yaw
            reader(device, shutdown, publish, **options)
        except OSError as error:
            if not shutdown.is_set():
                state(device.source, "unavailable", str(error))

    with ThreadPoolExecutor(thread_name_prefix="zed-imu") as pool:
        try:
            while not shutdown.is_set():
                watcher.poll()
                devices = discover()
                if shutdown.is_set():
                    break
                for source, worker in list(workers.items()):
                    if worker.done():
                        worker.result()
                        del workers[source]
                for source in (set(PILOT_PORTS.values()) | sequences.keys()) - devices.keys() - workers.keys():
                    state(source, "waiting", "no matching HID interface")
                for source, device in devices.items():
                    if source not in workers:
                        workers[source] = pool.submit(capture, device, sequences.setdefault(source, count(1)))
                shutdown.wait(1)
        finally:
            shutdown.set()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--output-dir", type=Path, default=Path.home() / "roboat-gcs" / "hardware")
    parser.add_argument("--sensor-settings", type=Path, help="follow shared Ground Control sensor settings")
    args = parser.parse_args()
    if not hasattr(select, "poll"):
        parser.error("ZED HID acquisition requires Linux hidraw")
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    shutdown = Event()
    for signum in (signal.SIGTERM, signal.SIGINT):
        signal.signal(signum, lambda *_: shutdown.set())
    run(args.output_dir, shutdown, revision=os.environ.get("ROBOAT_RELEASE", "unknown"),
        sensor_settings=args.sensor_settings)


if __name__ == "__main__":
    main()
