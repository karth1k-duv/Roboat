"""Publish OAK-D Pro W PoE preview JPEGs and optional stereo depth metadata.

The Pilot serves the file through ``camera_preview.SharedJpegPreview``. This
module owns the camera only while it runs. It opens CAM_A for color and adds
CAM_B/CAM_C only with --depth-output-dir. It reads the IMU only when
--imu-output is given. It leaves the IR laser and
flood light settings alone. DepthAI v3 and OpenCV are imported lazily so other
hosts and CI can import it without either dependency.

The camera is addressed only by an explicit IPv4 address. The provider never
runs device discovery and never falls back to the first available camera.

IMU output is not yet verified on the boat.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import ipaddress
import json
import math
import os
from pathlib import Path
import signal
import sys
import tempfile
from threading import Event
import time
from typing import NamedTuple

from roboat.core.sensor_settings import OAK_DEPTH_RATES, OAK_IMU_RATES, SensorSettingsWatcher, value_or


JPEG_MAX_BYTES = 2 * 1024 * 1024  # Matches the SharedJpegPreview read limit.
MAX_FPS = 60.0
DEFAULT_FPS = 60.0
MAX_PREVIEW_FPS = 30.0
DEFAULT_DEPTH_FPS = 5.0
MAX_DEPTH_FPS = 60.0
DEPTH_SIZE = (640, 400)
MAX_SIZE = (1280, 800)
DEFAULT_SIZE = MAX_SIZE
DEFAULT_QUALITY = 70
POLL_SECONDS = 0.005
STALL_SECONDS = 5.0
RETRY_SECONDS = 2.0
IMU_WRITE_SECONDS = 0.05
IMU_RATES = (*reversed(OAK_IMU_RATES), "max")
IMU_MAX_PROFILES = ((500, 400), (250, 200), (200, 200))
RATE_CHECK_SECONDS = 2.0
MIN_RATE_FRACTION = 0.90


class OakUnavailable(RuntimeError):
    """A required optional dependency is missing."""


class OakDeviceMismatch(RuntimeError):
    """The device that answered is not the camera that was requested."""


class _ProfileError(RuntimeError):
    def __init__(self, stream, reason):
        super().__init__(str(reason))
        self.stream = stream


class _Configuration(NamedTuple):
    size: tuple[int, int]
    fps: float
    preview_fps: float
    depth_fps: float
    imu_rate: int | str
    explicit_color: bool = False
    explicit_imu: bool = False


def parse_camera_ip(address):
    """Return a normalized unicast IPv4 address string or raise ValueError."""
    if not isinstance(address, str) or not address.strip():
        raise ValueError("An explicit OAK PoE IPv4 address is required")
    try:
        ip = ipaddress.IPv4Address(address.strip())
    except ipaddress.AddressValueError as error:
        raise ValueError(f"Invalid IPv4 address: {address!r}") from error
    # Link-local addresses stay allowed because PoE cameras can fall back to them.
    # The reserved range includes the limited broadcast address.
    if ip.is_unspecified or ip.is_loopback or ip.is_multicast or ip.is_reserved:
        raise ValueError(f"Not a usable camera unicast address: {ip}")
    return str(ip)


def is_complete_jpeg(payload):
    return (isinstance(payload, (bytes, bytearray)) and len(payload) >= 4
            and payload.startswith(b"\xff\xd8") and payload.endswith(b"\xff\xd9"))


def write_jpeg_atomic(path, payload, max_bytes=JPEG_MAX_BYTES):
    """Write a bounded JPEG beside ``path`` and replace ``path`` in one step."""
    if not is_complete_jpeg(payload):
        raise ValueError("Payload is not a complete JPEG")
    if len(payload) > max_bytes:
        raise ValueError(f"JPEG is {len(payload)} bytes, above the {max_bytes} byte limit")
    _write_atomic(path, payload)


def _write_atomic(path, payload):
    target = Path(path)
    descriptor, temporary = tempfile.mkstemp(
        prefix=f".{target.name}.", suffix=".tmp", dir=target.parent)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, target)
    except BaseException:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


def _load_depthai():
    try:
        import depthai
    except (ImportError, OSError) as error:
        raise OakUnavailable(f"DepthAI v3 is not installed: {error}") from error
    if not hasattr(depthai, "node") or not hasattr(getattr(depthai, "node"), "Camera"):
        raise OakUnavailable("Installed DepthAI does not provide the v3 Camera node")
    return depthai


def _load_cv2():
    try:
        import cv2
    except (ImportError, OSError) as error:
        raise OakUnavailable(f"OpenCV is not installed: {error}") from error
    return cv2


class _ImuWindow:
    """Keep running means in the report frame until the next file write."""

    def __init__(self, started):
        self.started = started
        self.counts = {"accelerometer": 0, "gyroscope": 0}
        self.means = dict.fromkeys(self.counts)

    def _add(self, kind, report, convert, last_reports):
        if report is None:
            return
        # DepthAI can repeat a slower sensor's sample in multiple IMUPackets.
        if hasattr(report, "getTimestampDevice"):
            timestamp = report.getTimestampDevice()
            if timestamp.total_seconds() <= 0 or timestamp == last_reports.get(kind):
                return
            last_reports[kind] = timestamp
        # DepthAI already reports acceleration in m/s² and gyro in rad/s.
        vector = [convert(report.x), convert(report.y), convert(report.z)]
        if not all(map(math.isfinite, vector)):
            return
        count = self.counts[kind] + 1
        previous = self.means[kind]
        self.means[kind] = vector if previous is None else [
            old * ((count - 1) / count) + new / count for old, new in zip(previous, vector)
        ]
        self.counts[kind] = count

    def drain(self, queue, last_reports):
        for message in queue.tryGetAll():
            for packet in message.packets:
                self._add("accelerometer", packet.acceleroMeter, float, last_reports)
                self._add("gyroscope", packet.gyroscope, math.degrees, last_reports)

    def acceleration_magnitude(self):
        acceleration = self.means["accelerometer"]
        return None if acceleration is None else math.hypot(*acceleration)

    def yaw_rate(self):
        acceleration = self.means["accelerometer"]
        gyro = self.means["gyroscope"]
        if acceleration is not None and gyro is not None:
            magnitude = self.acceleration_magnitude()
            if 7.0 <= magnitude <= 12.5:
                return sum(rate * (accel / magnitude) for rate, accel in zip(gyro, acceleration))
        return None


class OakJpegPublisher:
    """Acquire MJPEG from one PoE OAK and publish the latest preview at a capped rate."""

    def __init__(self, camera_ip, output_path, fps=DEFAULT_FPS, size=DEFAULT_SIZE,
                 quality=DEFAULT_QUALITY, expected_device_id=None, dai=None, cv=None,
                 monotonic=time.monotonic, rotate_180=False, imu_output=None, imu_rate=100,
                 wall_clock=time.time, depth_output_dir=None, depth_fps=DEFAULT_DEPTH_FPS,
                 preview_fps=MAX_PREVIEW_FPS, sensor_settings=None):
        self.camera_ip = parse_camera_ip(camera_ip)
        self.output_path = Path(output_path)
        fps = float(fps)
        if not 0 < fps <= MAX_FPS:
            raise ValueError(f"fps must be in (0, {MAX_FPS}]")
        width, height = (int(value) for value in size)
        if not (0 < width <= MAX_SIZE[0] and 0 < height <= MAX_SIZE[1]):
            raise ValueError(f"size must be within {MAX_SIZE[0]}x{MAX_SIZE[1]}")
        if width % 32 or height % 2:
            raise ValueError("OAK MJPEG needs a width divisible by 32 and an even height")
        quality = int(quality)
        if not 1 <= quality <= 95:
            raise ValueError("quality must be between 1 and 95")
        if imu_rate != "max" and (type(imu_rate) is not int or imu_rate not in IMU_RATES):
            raise ValueError(f"IMU rate must be one of {IMU_RATES}")
        self.fps = fps
        self.size = (width, height)
        preview_fps = float(preview_fps)
        if not math.isfinite(preview_fps) or preview_fps <= 0:
            raise ValueError("Preview fps must be finite and positive")
        self.preview_fps = min(preview_fps, MAX_PREVIEW_FPS)
        self.quality = quality
        self.expected_device_id = expected_device_id
        self.rotate_180 = bool(rotate_180)  # The camera is mounted upside down.
        self.color_status_path = self.output_path.with_suffix(".json")
        self.imu_output = Path(imu_output) if imu_output is not None else None
        paths = [path.resolve() for path in (self.output_path, self.color_status_path, self.imu_output)
                 if path is not None]
        if len(paths) != len(set(paths)):
            raise ValueError("Use separate RGB JPEG, RGB status, and IMU output paths")
        self.imu_rate = imu_rate
        depth_fps = float(depth_fps)
        if not math.isfinite(depth_fps) or depth_fps <= 0:
            raise ValueError("Depth fps must be finite and positive")
        self.depth_fps = min(depth_fps, MAX_DEPTH_FPS)
        self.depth_output_dir = Path(depth_output_dir) if depth_output_dir is not None else None
        if self.depth_output_dir is not None:
            depth_paths = {(self.depth_output_dir / filename).resolve()
                           for filename in ("oak-depth.jpg", "oak-depth.json")}
            if depth_paths.intersection(paths):
                raise ValueError("Use separate RGB, depth, and IMU output paths")
        self._dai = dai
        self._cv = cv
        self._monotonic = monotonic
        self._wall_clock = wall_clock
        self._settings = SensorSettingsWatcher(sensor_settings, monotonic=monotonic)
        self._defaults = _Configuration(self.size, self.fps, self.preview_fps, self.depth_fps, self.imu_rate)
        self._configuration = self._requested = self._defaults
        self._last_settings = None
        self.status = {
            "camera_ip": self.camera_ip, "output": str(self.output_path), "state": "idle",
            "device_id": None, "published": 0, "throttled": 0, "encode_failures": 0,
            "write_failures": 0, "open_failures": 0, "stalls": 0, "last_error": None,
            "imu_state": "off" if self.imu_output is None else "starting",
            "imu_published": 0, "imu_last_error": None,
            "depth_state": "off" if self.depth_output_dir is None else "starting",
            "depth_published": 0, "depth_failures": 0, "depth_last_error": None,
            "capture_profile": None, "capture_fps": None, "preview_fps": None, "color_fallback_reason": None,
            "depth_fallback_reason": None, "imu_fallback_reason": None,
        }

    def _error(self, state, error):
        self.status["state"] = state
        self.status["last_error"] = str(error)

    def _imu_error(self, state, error):
        self.status["imu_state"] = state
        self.status["imu_last_error"] = str(error)

    def _depth_error(self, error):
        self.status["depth_state"] = "failed"
        self.status["depth_failures"] += 1
        self.status["depth_last_error"] = str(error)

    def _modules(self):
        if self._dai is None:
            self._dai = _load_depthai()
        if self.depth_output_dir is not None and self._cv is None:
            self._cv = _load_cv2()
        return self._dai, self._cv

    def _check_identity(self, device):
        info_getter = getattr(device, "getDeviceInfo", None)
        if info_getter is not None:
            name = getattr(info_getter(), "name", None)
            # PoE devices report their address as the DeviceInfo name.
            if isinstance(name, str) and name and name != self.camera_ip:
                try:
                    ipaddress.IPv4Address(name)
                except ValueError:
                    pass
                else:
                    raise OakDeviceMismatch(f"Device answered as {name}, expected {self.camera_ip}")
        device_id = None
        if hasattr(device, "getDeviceId"):
            device_id = device.getDeviceId()
        self.status["device_id"] = device_id
        if self.expected_device_id is not None and device_id != self.expected_device_id:
            raise OakDeviceMismatch(
                f"Device ID {device_id!r} does not match expected {self.expected_device_id!r}")

    def _publish(self, frame, host_rotate):
        try:
            data = frame.getData()
            payload = bytes(data)
            if host_rotate and is_complete_jpeg(payload):
                import numpy as np

                cv = self._cv
                image = cv.imdecode(np.frombuffer(payload, dtype=np.uint8), cv.IMREAD_COLOR)
                image = cv.rotate(image, cv.ROTATE_180)
                ok, encoded = cv.imencode(".jpg", image, [cv.IMWRITE_JPEG_QUALITY, self.quality])
                payload = encoded.tobytes() if ok and encoded is not None else None
        except Exception as error:  # Bad frames must not stop the stream.
            self.status["encode_failures"] += 1
            self.status["last_error"] = f"encode: {error}"
            return
        if not is_complete_jpeg(payload):
            self.status["encode_failures"] += 1
            self.status["last_error"] = "encode: stream returned invalid JPEG data"
            return
        try:
            write_jpeg_atomic(self.output_path, payload)
        except (OSError, ValueError) as error:
            self.status["write_failures"] += 1
            self.status["last_error"] = f"write: {error}"
            return
        self.status["published"] += 1
        self.status["last_error"] = None

    def _open_color(self, dai, pipeline, profile):
        width, height, fps = profile
        camera = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        host_rotate = False
        if self.rotate_180:
            try:
                camera.setImageOrientation(dai.CameraImageOrientation.ROTATE_180_DEG)
            except (AttributeError, RuntimeError):
                if self._cv is None:
                    self._cv = _load_cv2()
                host_rotate = True
        output = camera.requestOutput((width, height), type=dai.ImgFrame.Type.NV12, fps=fps)
        encoder = pipeline.create(dai.node.VideoEncoder)
        encoder.setDefaultProfilePreset(fps, dai.VideoEncoderProperties.Profile.MJPEG)
        encoder.setQuality(self.quality)
        output.link(encoder.input)
        return encoder.bitstream.createOutputQueue(maxSize=16, blocking=False), host_rotate

    def _open_depth(self, dai, pipeline, fps):
        try:
            self.depth_output_dir.mkdir(parents=True, exist_ok=True)
            stereo = pipeline.create(dai.node.StereoDepth)
            for socket, input_port in ((dai.CameraBoardSocket.CAM_B, stereo.left),
                                       (dai.CameraBoardSocket.CAM_C, stereo.right)):
                camera = pipeline.create(dai.node.Camera).build(socket)
                output = camera.requestOutput(DEPTH_SIZE, type=dai.ImgFrame.Type.GRAY8, fps=fps)
                output.link(input_port)
            return stereo.depth.createOutputQueue(maxSize=16, blocking=False)
        except Exception as error:
            raise _ProfileError("depth", error) from error

    def _open_imu(self, dai, pipeline, profile):
        rates, reports = profile
        try:
            imu = pipeline.create(dai.node.IMU)
            for report, rate in zip(reports, rates):
                imu.enableIMUSensor(getattr(dai.IMUSensor, report), rate)
            imu.setBatchReportThreshold(5)
            imu.setMaxBatchReports(20)
            return imu.out.createOutputQueue(maxSize=50, blocking=False)
        except Exception as error:
            raise _ProfileError("imu", error) from error

    def _open(self, dai, color, depth, imu):
        device = None
        pipeline = None
        try:
            device = dai.Device(dai.DeviceInfo(self.camera_ip))
            self._check_identity(device)
            pipeline = dai.Pipeline(device)
            try:
                queue, host_rotate = self._open_color(dai, pipeline, color)
            except Exception as error:
                raise _ProfileError("color", error) from error
            depth_queue = self._open_depth(dai, pipeline, depth) if depth else None
            imu_queue = self._open_imu(dai, pipeline, imu) if imu else None
            try:
                pipeline.start()
            except Exception as error:
                raise _ProfileError("pipeline", error) from error
        except BaseException:
            self._close(pipeline, device)
            raise
        return device, pipeline, queue, imu_queue, depth_queue, host_rotate

    def _write_depth(self, cv, frame, capture_seconds):
        import numpy as np

        depth = np.asarray(frame.getFrame())  # StereoDepth's default unit is millimeters.
        if depth.ndim != 2 or not depth.size:
            raise ValueError("Expected a nonempty depth image")
        if self.rotate_180:
            depth = depth[::-1, ::-1]
        height, width = depth.shape
        valid = np.isfinite(depth) & (depth > 0)
        values = depth[valid]
        normalized = np.zeros(depth.shape, dtype=np.uint8)
        low = median = high = center_m = None
        if values.size:
            low = float(values.min())
            high = float(values.max())
            median = float(np.median(values))
            if low < high:
                normalized[valid] = 255 * ((values.astype(np.float32) - low) / (high - low))
            center = (slice(max(0, height // 2 - 4), height // 2 + 5),
                      slice(max(0, width // 2 - 4), width // 2 + 5))
            center_values = depth[center][valid[center]]
            if center_values.size:
                center_m = float(np.median(center_values)) / 1000
        colored = cv.applyColorMap(normalized, cv.COLORMAP_JET)
        colored[~valid] = (0, 0, 0)
        ok, encoded = cv.imencode(".jpg", colored, [cv.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok or encoded is None:
            raise ValueError("Depth JPEG encoding failed")
        summary = json.dumps({
            "schema_version": 1, "capture_seconds": capture_seconds, "time_source": "host_receive",
            "depth_units": "meters", "width": width, "height": height, "rotate_180": self.rotate_180,
            "min_m": None if low is None else low / 1000,
            "median_m": None if median is None else median / 1000,
            "max_m": None if high is None else high / 1000,
            "center_depth_m": center_m, "valid_fraction": values.size / depth.size,
            "capture_profile": self.status["depth_profile"],
            "capture_fps": self.status["depth_capture_fps"],
            "fallback_reason": self.status["depth_fallback_reason"],
        }, allow_nan=False).encode("utf-8")
        write_jpeg_atomic(self.depth_output_dir / "oak-depth.jpg", encoded.tobytes())
        _write_atomic(self.depth_output_dir / "oak-depth.json", summary)

    def _finish_depth_write(self, pending):
        try:
            pending.result()
        except Exception as error:
            self._depth_error(error)
        else:
            self.status["depth_state"] = "streaming"
            self.status["depth_published"] += 1
            self.status["depth_last_error"] = None

    def _write_imu_window(self, window, now, capture_seconds):
        rates, reports = self.status["imu_profile"]
        elapsed = now - window.started
        calibrated = reports[0] != "ACCELEROMETER_RAW"
        payload = json.dumps({
            "schema_version": 1, "source": "OAK-D Pro W IMU", "device_id": self.status["device_id"],
            "camera_ip": self.camera_ip, "capture_seconds": capture_seconds, "time_source": "host_receive",
            "window_seconds": elapsed, "sample_count": window.counts,
            "rate_hz": rates[0] if rates[0] == rates[1] else None,
            "requested_rate_hz": dict(zip(window.counts, rates)),
            "measured_rate_hz": {kind: round(count / elapsed, 2) for kind, count in window.counts.items()},
            "report_types": dict(zip(window.counts, reports)),
            "fallback_reason": self.status["imu_fallback_reason"],
            "acceleration_mps2": window.means["accelerometer"], "angular_velocity_dps": window.means["gyroscope"],
            "acceleration_magnitude_mps2": window.acceleration_magnitude(),
            "frame": "oak_imu_rdf" if calibrated else "oak_imu_sensor",
            "axes_note": "Apply the IMU mount transform to express these vectors in the boat body frame.",
            "mount_rotation_deg": 180 if self.rotate_180 else 0,
            "acceleration_includes_gravity": True, "yaw_rate_dps": window.yaw_rate(),
            "yaw_reference": "gravity_aligned_up",
        }, allow_nan=False).encode("utf-8")
        _write_atomic(self.imu_output, payload)

    def _finish_imu_write(self, pending):
        pending.result()
        self.status["imu_published"] += 1

    def _profiles(self, dai):
        slower_color = min(30.0, self.fps)
        color = list(dict.fromkeys([
            (*self.size, self.fps), (*self.size, slower_color),
            (min(640, self.size[0]), min(400, self.size[1]), slower_color),
        ]))
        depth = [self.depth_fps, *(fps for fps in OAK_DEPTH_RATES[1:] if fps < self.depth_fps)]
        if self.imu_rate == "max":
            rates = IMU_MAX_PROFILES
        elif self._configuration.explicit_imu or self.imu_rate == 400:
            rates = [pair for pair in (*IMU_MAX_PROFILES, (100, 100), (50, 50), (25, 25))
                     if pair[1] <= self.imu_rate]
        else:
            rates = ((self.imu_rate, self.imu_rate),)
        raw = ("ACCELEROMETER_RAW", "GYROSCOPE_RAW")
        sensor = getattr(dai, "IMUSensor", None)
        accel = ("ACCELEROMETER_CALIBRATED" if hasattr(sensor, "ACCELEROMETER_CALIBRATED")
                 else "ACCELEROMETER")
        calibrated = (accel, "GYROSCOPE_CALIBRATED")
        report_pairs = [raw]
        if all(hasattr(sensor, report) for report in calibrated):
            report_pairs.insert(0, calibrated)
        if self._configuration.explicit_imu:
            imu = [(pair, reports) for pair in rates for reports in report_pairs]
        else:
            imu = [(pair, reports) for reports in report_pairs for pair in rates]
        return {
            "color": color,
            "depth": [*depth, None] if self.depth_output_dir is not None else [None],
            "imu": [*imu, None] if self.imu_output is not None else [None],
        }

    def _requested_configuration(self):
        settings = self._settings.poll()
        if settings is self._last_settings:
            return self._requested
        self._last_settings = settings
        color = settings["oak_color"]
        profile = color["profile"]
        size, fps = self._defaults.size, self._defaults.fps
        if profile != "max":
            resolution, rate = profile.split("@")
            size = tuple(map(int, resolution.split("x")))
            fps = float(rate)
        imu_rate = settings["oak_imu"]["rate"]
        self._requested = _Configuration(
            size, fps, value_or(color["preview_fps"], self._defaults.preview_fps),
            value_or(settings["oak_depth"]["fps"], self._defaults.depth_fps),
            value_or(imu_rate, self._defaults.imu_rate), profile != "max", imu_rate != "max",
        )
        return self._requested

    def _settings_changed(self):
        return self._requested_configuration() != self._configuration

    def _write_color_status(self):
        payload = json.dumps({
            "schema_version": 1, "updated_seconds": self._wall_clock(),
            "capture_profile": self.status["capture_profile"],
            "capture_fps": self.status["capture_fps"],
            "preview_fps": self.status["preview_fps"],
            "preview_limit_fps": self.preview_fps,
            "fallback_reason": self.status["color_fallback_reason"],
            "depth_fallback_reason": self.status["depth_fallback_reason"],
            "imu_fallback_reason": self.status["imu_fallback_reason"],
            "state": self.status["state"],
            "last_error": self.status["last_error"],
        }, allow_nan=False).encode("utf-8")
        try:
            _write_atomic(self.color_status_path, payload)
        except OSError as error:
            self.status["write_failures"] += 1
            self.status["last_error"] = f"color status: {error}"

    def run_once(self, shutdown):
        """Select profiles and publish until shutdown, stall, or loss."""
        config = self._configuration = self._requested_configuration()
        self.size, self.fps, self.preview_fps = config.size, config.fps, config.preview_fps
        self.depth_fps, self.imu_rate = config.depth_fps, config.imu_rate
        dai, cv = self._modules()
        preferred = self._profiles(dai)
        profiles = {stream: options.copy() for stream, options in preferred.items()}
        requested = {stream: options[0] for stream, options in profiles.items()}
        reasons = dict.fromkeys(profiles)
        try:
            while not shutdown.is_set() and not self._settings_changed():
                self.status.update(state="opening", capture_profile=None, capture_fps=None, preview_fps=None,
                                   last_error=None, depth_last_error=None, imu_last_error=None)
                color, depth, imu = (options[0] for options in profiles.values())
                try:
                    resources = self._open(dai, color, depth, imu)
                except _ProfileError as error:
                    failure = error
                else:
                    width, height, fps = color
                    self.status.update(
                        capture_profile=f"{width}x{height}@{fps:g} MJPEG",
                        depth_profile=f"{DEPTH_SIZE[0]}x{DEPTH_SIZE[1]}@{depth:g}" if depth else None,
                        depth_capture_fps=None, imu_profile=imu, state="streaming",
                        imu_state="streaming" if imu else "disabled" if self.imu_output else "off",
                        depth_state="starting" if depth else "failed" if self.depth_output_dir else "off",
                    )
                    for stream, reason in reasons.items():
                        self.status[f"{stream}_fallback_reason"] = (
                            reason if profiles[stream][0] != requested[stream] else None
                        )
                    try:
                        return self._stream(shutdown, cv, resources, fps, depth, imu,
                                            retry_color=len(profiles["color"]) > 1)
                    except _ProfileError as error:
                        failure = error
                stream = failure.stream
                unknown_node = stream == "pipeline"
                if unknown_node:
                    stream = next((name for name, options in profiles.items() if len(options) > 1), "color")
                reason = f"{stream} {profiles[stream][0]}: {str(failure)[:300]}"
                reasons[stream] = " | ".join(filter(None, (reasons[stream], reason)))[-3500:]
                self.status[f"{stream}_fallback_reason"] = reasons[stream]
                if len(profiles[stream]) == 1:
                    raise failure
                rejected = profiles[stream].pop(0)
                if unknown_node:
                    # When another stream changes, retry the preferred profiles
                    # that could have failed only in the previous combination.
                    for earlier in profiles:
                        if earlier == stream:
                            break
                        profiles[earlier] = preferred[earlier].copy()
                else:
                    preferred[stream].remove(rejected)
            self.status["state"] = "stopped"
            return True
        except OakDeviceMismatch as error:
            self.status["open_failures"] += 1
            self._error("wrong_device", error)
            raise
        except Exception as error:
            self.status["open_failures"] += 1
            self._error("open_failed", error)
            return False
        finally:
            self._write_color_status()

    def _stream(self, shutdown, cv, resources, color_fps, depth_fps, imu_profile, *, retry_color):
        device, pipeline, queue, imu_queue, depth_queue, host_rotate = resources
        interval = 1.0 / self.preview_fps
        started = self._monotonic()
        next_publish = next_status = next_depth = started
        rate_start = None
        published_at_rate_start = self.status["published"]
        color_count = depth_count = 0
        imu_counts = [0, 0]
        last_reports = {}
        last_frame = None
        window = _ImuWindow(started)
        writer = None
        pending = None
        depth_writer = None
        depth_pending = None
        try:
            if depth_queue is not None:
                try:
                    depth_writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="oak-depth")
                except Exception as error:
                    self._depth_error(error)
            while not shutdown.is_set() and not self._settings_changed() and pipeline.isRunning():
                frames = queue.tryGetAll()
                now = self._monotonic()
                color_count += len(frames)
                if imu_queue is not None:
                    try:
                        if writer is None:
                            writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="oak-imu")
                        if pending is not None and pending.done():
                            completed, pending = pending, None
                            self._finish_imu_write(completed)
                        before = tuple(window.counts.values())
                        try:
                            window.drain(imu_queue, last_reports)
                        except Exception as error:
                            if (self.imu_rate == "max" or self._configuration.explicit_imu
                                    or imu_profile[1][0] != "ACCELEROMETER_RAW"):
                                raise _ProfileError("imu", error) from error
                            raise
                        for index, count in enumerate(window.counts.values()):
                            imu_counts[index] += count - before[index]
                        if (pending is None and any(window.counts.values())
                                and now - window.started >= IMU_WRITE_SECONDS):
                            # Keep one write in flight so IMU fsync stays off the preview loop.
                            pending = writer.submit(self._write_imu_window, window, now, self._wall_clock())
                            window = _ImuWindow(now)
                    except _ProfileError:
                        raise
                    except Exception as error:
                        self._imu_error("failed", error)
                        imu_queue = None
                if depth_writer is not None:
                    if depth_pending is not None and depth_pending.done():
                        self._finish_depth_write(depth_pending)
                        depth_pending = None
                    try:
                        depth_frames = depth_queue.tryGetAll()
                    except Exception as error:
                        raise _ProfileError("depth", error) from error
                    depth_count += len(depth_frames)
                    if depth_frames and depth_pending is None and now + 1e-9 >= next_depth:
                        next_depth = now + 1 / min(depth_fps, MAX_PREVIEW_FPS)
                        depth_pending = depth_writer.submit(
                            self._write_depth, cv, depth_frames[-1], self._wall_clock(),
                        )
                if rate_start is None and frames:
                    rate_start = now
                    published_at_rate_start = self.status["published"]
                    color_count = depth_count = 0
                    imu_counts = [0, 0]
                elapsed = 0 if rate_start is None else now - rate_start
                if elapsed >= RATE_CHECK_SECONDS and not shutdown.is_set():
                    color_rate = self.status["capture_fps"] = round(color_count / elapsed, 2)
                    published = self.status["published"]
                    self.status["preview_fps"] = round((published - published_at_rate_start) / elapsed, 2)
                    published_at_rate_start = published
                    if retry_color and self._configuration.explicit_color and color_rate < MIN_RATE_FRACTION * color_fps:
                        raise _ProfileError("color", f"received {color_rate:g} fps over {elapsed:.2f} s")
                    if depth_writer is not None:
                        measured = self.status["depth_capture_fps"] = round(depth_count / elapsed, 2)
                        if measured < MIN_RATE_FRACTION * depth_fps:
                            raise _ProfileError("depth", f"received {measured:g} fps over {elapsed:.2f} s")
                    if imu_queue is not None:
                        measured = tuple(round(count / elapsed, 2) for count in imu_counts)
                        if (self.imu_rate == "max" or self._configuration.explicit_imu) and any(
                            rate < target * MIN_RATE_FRACTION for rate, target in zip(measured, imu_profile[0])
                        ):
                            raise _ProfileError("imu", f"received accel/gyro {measured} Hz over {elapsed:.2f} s")
                        if imu_profile[1][0] != "ACCELEROMETER_RAW" and not all(imu_counts):
                            raise _ProfileError("imu", "Missing calibrated IMU reports")
                    rate_start = now
                    color_count = depth_count = 0
                    imu_counts = [0, 0]
                if not frames:
                    if now - (started if last_frame is None else last_frame) > STALL_SECONDS:
                        self.status["stalls"] += 1
                        if last_frame is None and retry_color:
                            raise _ProfileError("color", "Pipeline started but no color frame arrived")
                        self._error("stalled", f"No frame for {STALL_SECONDS:.0f} s")
                        return False
                    shutdown.wait(POLL_SECONDS)
                    continue
                last_frame = now
                if now + 1e-9 < next_publish:
                    self.status["throttled"] += len(frames)
                    continue
                next_publish = now + interval
                self.status["throttled"] += len(frames) - 1
                self._publish(frames[-1], host_rotate)
                if now >= next_status:
                    self._write_color_status()
                    next_status = now + 1.0
            if not shutdown.is_set() and not self._settings_changed():
                if last_frame is None and retry_color:
                    raise _ProfileError("color", "Pipeline stopped before any color frame arrived")
                self._error("disconnected", "Pipeline stopped running")
                return False
        except _ProfileError:
            raise
        except Exception as error:
            self._error("stream_failed", error)
            return False
        finally:
            self._close(pipeline, device)
            if depth_writer is not None:
                depth_writer.shutdown()
                if depth_pending is not None:
                    self._finish_depth_write(depth_pending)
            if writer is not None:
                writer.shutdown()
                if pending is not None:
                    try:
                        self._finish_imu_write(pending)
                    except Exception as error:
                        self._imu_error("failed", error)
        if self.status["capture_fps"] is None and color_count and rate_start is not None and last_frame > rate_start:
            self.status["capture_fps"] = round(color_count / (last_frame - rate_start), 2)
        self.status["state"] = "stopped"
        return True

    @staticmethod
    def _close(pipeline, device):
        for resource, method in ((pipeline, "stop"), (device, "close")):
            if resource is not None and hasattr(resource, method):
                try:
                    getattr(resource, method)()
                except Exception:
                    pass

    def run(self, shutdown=None, retry_seconds=RETRY_SECONDS):
        """Publish until shutdown, reopening the same IP after recoverable loss."""
        done = Event() if shutdown is None else shutdown
        while not done.is_set():
            stopped = self.run_once(done)
            if self._settings_changed():
                continue
            if stopped:
                return self.status
            done.wait(retry_seconds)
        self.status["state"] = "stopped"
        return self.status


def _size(text):
    try:
        width, height = text.lower().split("x")
        return int(width), int(height)
    except ValueError as error:
        raise argparse.ArgumentTypeError("size must look like 640x400") from error


def _imu_rate(text):
    try:
        return "max" if text == "max" else int(text)
    except ValueError as error:
        raise argparse.ArgumentTypeError("IMU rate must be an integer or max") from error


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ip", required=True, help="verified PoE IPv4 address of the OAK-D Pro W")
    parser.add_argument("--output", required=True, type=Path, help="JPEG path read by Pilot --oak-preview")
    parser.add_argument("--fps", type=float, default=DEFAULT_FPS, help=f"color capture rate, at most {MAX_FPS:g}")
    parser.add_argument("--color-size", "--size", type=_size, default=DEFAULT_SIZE,
                        help="WIDTHxHEIGHT with width divisible by 32 and even height (default 1280x800)")
    parser.add_argument("--preview-fps", type=float, default=MAX_PREVIEW_FPS,
                        help="host color preview rate, capped at 30")
    parser.add_argument("--quality", type=int, default=DEFAULT_QUALITY)
    parser.add_argument("--device-id", help="optional expected DepthAI device ID to confirm the camera")
    parser.add_argument("--rotate-180", action="store_true", help="rotate the preview for an upside-down mount")
    parser.add_argument("--imu-output", type=Path, help="optional IMU JSON path, usually oak-imu.json beside the JPEG")
    parser.add_argument("--imu-rate", type=_imu_rate, choices=IMU_RATES, default=100,
                        help="IMU sample rate in Hz or max to negotiate per sensor")
    parser.add_argument("--depth-output-dir", type=Path, help="publish oak-depth.jpg and oak-depth.json")
    parser.add_argument("--depth-fps", type=float, default=DEFAULT_DEPTH_FPS,
                        help=f"depth capture rate (default {DEFAULT_DEPTH_FPS:g}, capped at {MAX_DEPTH_FPS:g})")
    parser.add_argument("--sensor-settings", type=Path, help="follow shared Ground Control sensor settings")
    args = parser.parse_args(argv)
    try:
        publisher = OakJpegPublisher(args.ip, args.output, args.fps, args.color_size, args.quality,
                                     args.device_id, rotate_180=args.rotate_180,
                                     imu_output=args.imu_output, imu_rate=args.imu_rate,
                                     depth_output_dir=args.depth_output_dir, depth_fps=args.depth_fps,
                                     preview_fps=args.preview_fps, sensor_settings=args.sensor_settings)
        if not args.output.parent.is_dir():
            raise ValueError(f"Output directory does not exist: {args.output.parent}")
        if args.imu_output is not None and not args.imu_output.parent.is_dir():
            raise ValueError(f"IMU output directory does not exist: {args.imu_output.parent}")
        publisher._modules()
    except (ValueError, OakUnavailable) as error:
        print(f"oak_preview: {error}", file=sys.stderr)
        return 2
    shutdown = Event()
    previous_sigterm = signal.signal(signal.SIGTERM, lambda *_: shutdown.set())
    try:
        publisher.run(shutdown)
    except OakDeviceMismatch as error:
        print(f"oak_preview: {error}", file=sys.stderr)
        return 3
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGTERM, previous_sigterm)
    return 0


if __name__ == "__main__":
    sys.exit(main())
