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


JPEG_MAX_BYTES = 2 * 1024 * 1024  # Matches the SharedJpegPreview read limit.
MAX_FPS = 30.0
DEFAULT_FPS = 15.0
DEFAULT_DEPTH_FPS = 5.0
MAX_DEPTH_FPS = 15.0
DEPTH_SIZE = (640, 400)
DEFAULT_SIZE = (640, 400)
MAX_SIZE = (1280, 800)
DEFAULT_QUALITY = 70
POLL_SECONDS = 0.01
STALL_SECONDS = 5.0
RETRY_SECONDS = 2.0
IMU_WRITE_SECONDS = 0.05
IMU_RATES = (25, 50, 100, 200)


class OakUnavailable(RuntimeError):
    """A required optional dependency is missing."""


class OakDeviceMismatch(RuntimeError):
    """The device that answered is not the camera that was requested."""


class _OakImuOpenError(RuntimeError):
    """The preview failed to start with an IMU node in the pipeline."""


class _OakDepthOpenError(RuntimeError):
    """The preview failed to build or start with stereo depth enabled."""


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
    """Keep running means in the chip frame until the next file write."""

    def __init__(self, started):
        self.started = started
        self.counts = {"accelerometer": 0, "gyroscope": 0}
        self.means = dict.fromkeys(self.counts)

    def _add(self, kind, report, convert):
        if report is None:
            return
        vector = [convert(report.x), convert(report.y), convert(report.z)]
        if not all(map(math.isfinite, vector)):
            return
        count = self.counts[kind] + 1
        previous = self.means[kind]
        self.means[kind] = vector if previous is None else [
            old * ((count - 1) / count) + new / count for old, new in zip(previous, vector)
        ]
        self.counts[kind] = count

    def drain(self, queue):
        for message in queue.tryGetAll():
            for packet in message.packets:
                self._add("accelerometer", packet.acceleroMeter, float)
                self._add("gyroscope", packet.gyroscope, math.degrees)

    def yaw_rate(self):
        acceleration = self.means["accelerometer"]
        gyro = self.means["gyroscope"]
        if acceleration is not None and gyro is not None:
            magnitude = math.hypot(*acceleration)
            if 7.0 <= magnitude <= 12.5:
                return sum(rate * (accel / magnitude) for rate, accel in zip(gyro, acceleration))
        return None


class OakJpegPublisher:
    """Stream CAM_A from one PoE OAK at a capped rate into a shared JPEG file."""

    def __init__(self, camera_ip, output_path, fps=DEFAULT_FPS, size=DEFAULT_SIZE,
                 quality=DEFAULT_QUALITY, expected_device_id=None, dai=None, cv=None,
                 monotonic=time.monotonic, rotate_180=False, imu_output=None, imu_rate=100,
                 wall_clock=time.time, depth_output_dir=None, depth_fps=DEFAULT_DEPTH_FPS):
        self.camera_ip = parse_camera_ip(camera_ip)
        self.output_path = Path(output_path)
        fps = float(fps)
        if not 0 < fps <= MAX_FPS:
            raise ValueError(f"fps must be in (0, {MAX_FPS}]")
        width, height = (int(value) for value in size)
        if not (0 < width <= MAX_SIZE[0] and 0 < height <= MAX_SIZE[1]):
            raise ValueError(f"size must be within {MAX_SIZE[0]}x{MAX_SIZE[1]}")
        quality = int(quality)
        if not 1 <= quality <= 95:
            raise ValueError("quality must be between 1 and 95")
        if type(imu_rate) is not int or imu_rate not in IMU_RATES:
            raise ValueError(f"IMU rate must be one of {IMU_RATES}")
        self.fps = fps
        self.size = (width, height)
        self.quality = quality
        self.expected_device_id = expected_device_id
        self.rotate_180 = bool(rotate_180)  # The camera is mounted upside down.
        self.imu_output = Path(imu_output) if imu_output is not None else None
        if self.imu_output is not None and self.imu_output.resolve() == self.output_path.resolve():
            raise ValueError("Use separate JPEG and IMU output paths")
        self.imu_rate = imu_rate
        depth_fps = float(depth_fps)
        if not math.isfinite(depth_fps) or depth_fps <= 0:
            raise ValueError("Depth fps must be finite and positive")
        self.depth_fps = min(depth_fps, MAX_DEPTH_FPS)
        self.depth_output_dir = Path(depth_output_dir) if depth_output_dir is not None else None
        if self.depth_output_dir is not None:
            depth_paths = {(self.depth_output_dir / filename).resolve()
                           for filename in ("oak-depth.jpg", "oak-depth.json")}
            if any(path is not None and path.resolve() in depth_paths
                   for path in (self.output_path, self.imu_output)):
                raise ValueError("Use separate RGB, depth, and IMU output paths")
        self._dai = dai
        self._cv = cv
        self._monotonic = monotonic
        self._wall_clock = wall_clock
        self.status = {
            "camera_ip": self.camera_ip, "output": str(self.output_path), "state": "idle",
            "device_id": None, "published": 0, "throttled": 0, "encode_failures": 0,
            "write_failures": 0, "open_failures": 0, "stalls": 0, "last_error": None,
            "imu_state": "off" if self.imu_output is None else "starting",
            "imu_published": 0, "imu_last_error": None,
            "depth_state": "off" if self.depth_output_dir is None else "starting",
            "depth_published": 0, "depth_failures": 0, "depth_last_error": None,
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
        if self._cv is None:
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

    def _publish(self, cv, frame):
        try:
            image = frame.getCvFrame()
            if self.rotate_180:
                image = cv.rotate(image, cv.ROTATE_180)
            ok, encoded = cv.imencode(".jpg", image, [cv.IMWRITE_JPEG_QUALITY, self.quality])
            payload = encoded.tobytes() if ok and encoded is not None else None
        except Exception as error:  # Bad frames must not stop the stream.
            self.status["encode_failures"] += 1
            self.status["last_error"] = f"encode: {error}"
            return
        if not is_complete_jpeg(payload):
            self.status["encode_failures"] += 1
            self.status["last_error"] = "encode: OpenCV returned invalid JPEG data"
            return
        try:
            write_jpeg_atomic(self.output_path, payload)
        except (OSError, ValueError) as error:
            self.status["write_failures"] += 1
            self.status["last_error"] = f"write: {error}"
            return
        self.status["published"] += 1
        self.status["last_error"] = None

    def _open_depth(self, dai, pipeline):
        try:
            self.depth_output_dir.mkdir(parents=True, exist_ok=True)
            stereo = pipeline.create(dai.node.StereoDepth)
            for socket, input_port in ((dai.CameraBoardSocket.CAM_B, stereo.left),
                                       (dai.CameraBoardSocket.CAM_C, stereo.right)):
                camera = pipeline.create(dai.node.Camera).build(socket)
                output = camera.requestOutput(DEPTH_SIZE, type=dai.ImgFrame.Type.GRAY8, fps=self.depth_fps)
                output.link(input_port)
            return stereo.depth.createOutputQueue(maxSize=1, blocking=False)
        except Exception as error:
            raise _OakDepthOpenError(str(error)) from error

    def _open(self, dai, with_imu, with_depth):
        device = None
        pipeline = None
        imu_added = False
        imu_queue = None
        depth_queue = None
        try:
            device = dai.Device(dai.DeviceInfo(self.camera_ip))
            self._check_identity(device)
            pipeline = dai.Pipeline(device)
            camera = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
            output = camera.requestOutput(self.size, type=dai.ImgFrame.Type.BGR888p, fps=self.fps)
            queue = output.createOutputQueue(maxSize=1, blocking=False)
            if with_imu:
                try:
                    imu = pipeline.create(dai.node.IMU)
                    imu_added = True
                    imu.enableIMUSensor(
                        [dai.IMUSensor.ACCELEROMETER_RAW, dai.IMUSensor.GYROSCOPE_RAW], self.imu_rate,
                    )
                    imu.setBatchReportThreshold(1)
                    imu.setMaxBatchReports(10)
                    imu_queue = imu.out.createOutputQueue(maxSize=50, blocking=False)
                except Exception as error:
                    self._imu_error("failed", error)
            if with_depth:
                depth_queue = self._open_depth(dai, pipeline)
            try:
                pipeline.start()
            except Exception as error:
                if with_depth:
                    raise _OakDepthOpenError(str(error)) from error
                raise
        except BaseException as error:
            self._close(pipeline, device)
            if imu_added and isinstance(error, Exception) and not isinstance(error, _OakDepthOpenError):
                raise _OakImuOpenError(str(error)) from error
            raise
        return device, pipeline, queue, imu_queue, depth_queue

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

    def _write_imu_window(self, window, now):
        payload = json.dumps({
            "schema_version": 1, "source": "OAK-D Pro W IMU", "device_id": self.status["device_id"],
            "camera_ip": self.camera_ip, "capture_seconds": self._wall_clock(), "time_source": "host_receive",
            "window_seconds": now - window.started, "sample_count": window.counts, "rate_hz": self.imu_rate,
            "acceleration_mps2": window.means["accelerometer"], "angular_velocity_dps": window.means["gyroscope"],
            "frame": "oak_imu_sensor", "mount_rotation_deg": 180 if self.rotate_180 else 0,
            "axes_note": "Vectors are in the IMU chip frame and are not rotated into the boat body frame.",
            "acceleration_includes_gravity": True, "yaw_rate_dps": window.yaw_rate(),
            "yaw_reference": "gravity_aligned_up",
        }, allow_nan=False).encode("utf-8")
        _write_atomic(self.imu_output, payload)

    def _finish_imu_write(self, pending):
        pending.result()
        self.status["imu_published"] += 1

    def run_once(self, shutdown):
        """Open the camera, publish until shutdown, stall, or loss, then close it."""
        dai, cv = self._modules()
        self.status["state"] = "opening"
        with_imu = self.imu_output is not None and self.status["imu_state"] != "disabled"
        with_depth = self.depth_output_dir is not None
        if with_imu:
            self.status["imu_state"] = "starting"
            self.status["imu_last_error"] = None
        if with_depth:
            self.status.update(depth_state="starting", depth_last_error=None)
        try:
            imu_open_error = None
            while True:
                try:
                    device, pipeline, queue, imu_queue, depth_queue = self._open(dai, with_imu, with_depth)
                    break
                except _OakDepthOpenError as error:
                    self._depth_error(error)
                    with_depth = False
                except _OakImuOpenError as error:
                    self._imu_error("failed", error)
                    imu_open_error = error
                    with_imu = False
            if imu_open_error is not None:
                self._imu_error("disabled", imu_open_error)
        except OakDeviceMismatch as error:
            self.status["open_failures"] += 1
            self._error("wrong_device", error)
            raise
        except Exception as error:
            self.status["open_failures"] += 1
            self._error("open_failed", error)
            return False

        self.status["state"] = "streaming"
        if imu_queue is not None:
            self.status["imu_state"] = "streaming"
        interval = 1.0 / self.fps
        slack = 0.12 * interval
        next_publish = None
        last_frame = self._monotonic()
        window = _ImuWindow(last_frame)
        writer = None
        pending = None
        depth_writer = None
        depth_pending = None
        next_depth = last_frame
        depth_interval = 1 / self.depth_fps
        try:
            if depth_queue is not None:
                try:
                    depth_writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="oak-depth")
                except Exception as error:
                    self._depth_error(error)
            while not shutdown.is_set() and pipeline.isRunning():
                frame = queue.tryGet()
                now = self._monotonic()
                if imu_queue is not None:
                    try:
                        if writer is None:
                            writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="oak-imu")
                        if pending is not None and pending.done():
                            completed, pending = pending, None
                            self._finish_imu_write(completed)
                        window.drain(imu_queue)
                        if (pending is None and any(window.counts.values())
                                and now - window.started >= IMU_WRITE_SECONDS):
                            # Keep one write in flight so IMU fsync stays off the preview loop.
                            pending = writer.submit(self._write_imu_window, window, now)
                            window = _ImuWindow(now)
                    except Exception as error:
                        self._imu_error("failed", error)
                        imu_queue = None
                if depth_writer is not None:
                    if depth_pending is not None and depth_pending.done():
                        self._finish_depth_write(depth_pending)
                        depth_pending = None
                    if depth_pending is None and now >= next_depth:
                        try:
                            depth_frame = depth_queue.tryGet()
                            if depth_frame is not None:
                                next_depth = now + depth_interval
                                depth_pending = depth_writer.submit(
                                    self._write_depth, cv, depth_frame, self._wall_clock(),
                                )
                        except Exception as error:
                            next_depth = now + depth_interval
                            self._depth_error(error)
                if frame is None:
                    if now - last_frame > STALL_SECONDS:
                        self.status["stalls"] += 1
                        self._error("stalled", f"No frame for {STALL_SECONDS:.0f} s")
                        return False
                    shutdown.wait(POLL_SECONDS)
                    continue
                last_frame = now
                if next_publish is not None and now < next_publish - slack:
                    self.status["throttled"] += 1
                    continue
                next_publish = now + interval if next_publish is None else max(next_publish + interval, now)
                self._publish(cv, frame)
            if not shutdown.is_set():
                self._error("disconnected", "Pipeline stopped running")
                return False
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
            if self.run_once(done):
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


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ip", required=True, help="verified PoE IPv4 address of the OAK-D Pro W")
    parser.add_argument("--output", required=True, type=Path, help="JPEG path read by Pilot --oak-preview")
    parser.add_argument("--fps", type=float, default=DEFAULT_FPS, help=f"preview rate, at most {MAX_FPS:g}")
    parser.add_argument("--size", type=_size, default=DEFAULT_SIZE, help="WIDTHxHEIGHT, default 640x400")
    parser.add_argument("--quality", type=int, default=DEFAULT_QUALITY)
    parser.add_argument("--device-id", help="optional expected DepthAI device ID to confirm the camera")
    parser.add_argument("--rotate-180", action="store_true", help="rotate the preview for an upside-down mount")
    parser.add_argument("--imu-output", type=Path, help="optional IMU JSON path, usually oak-imu.json beside the JPEG")
    parser.add_argument("--imu-rate", type=int, choices=IMU_RATES, default=100, help="IMU sample rate in Hz")
    parser.add_argument("--depth-output-dir", type=Path, help="publish oak-depth.jpg and oak-depth.json")
    parser.add_argument("--depth-fps", type=float, default=DEFAULT_DEPTH_FPS,
                        help=f"depth preview rate (default {DEFAULT_DEPTH_FPS:g}, capped at {MAX_DEPTH_FPS:g})")
    args = parser.parse_args(argv)
    try:
        publisher = OakJpegPublisher(args.ip, args.output, args.fps, args.size, args.quality,
                                     args.device_id, rotate_180=args.rotate_180,
                                     imu_output=args.imu_output, imu_rate=args.imu_rate,
                                     depth_output_dir=args.depth_output_dir, depth_fps=args.depth_fps)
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
