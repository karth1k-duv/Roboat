"""Publish a low-rate OAK-D Pro W PoE RGB preview as an atomically replaced JPEG.

The Pilot serves the file through ``camera_preview.SharedJpegPreview``. This
module owns the camera only while it runs and only opens one CAM_A color
stream. It never changes the IR laser, flood light, IMU, or other device
settings. DepthAI v3 and OpenCV are imported lazily so other hosts and CI can
import it without either dependency.

The camera is addressed only by an explicit IPv4 address. The provider never
runs device discovery and never falls back to the first available camera.

Not yet verified on hardware: the API calls follow the public Luxonis v3
examples (multi-device setup and camera output), but no run against a real
OAK-D Pro W PoE has been recorded.
"""

import argparse
import ipaddress
import os
from pathlib import Path
import signal
import sys
import tempfile
from threading import Event
import time


JPEG_MAX_BYTES = 2 * 1024 * 1024  # Matches the SharedJpegPreview read limit.
MAX_FPS = 10.0
DEFAULT_FPS = 5.0
DEFAULT_SIZE = (640, 400)
MAX_SIZE = (1280, 800)
DEFAULT_QUALITY = 70
POLL_SECONDS = 0.02
STALL_SECONDS = 5.0
RETRY_SECONDS = 2.0


class OakUnavailable(RuntimeError):
    """A required optional dependency is missing."""


class OakDeviceMismatch(RuntimeError):
    """The device that answered is not the camera that was requested."""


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


class OakJpegPublisher:
    """Stream CAM_A from one PoE OAK at a capped rate into a shared JPEG file."""

    def __init__(self, camera_ip, output_path, fps=DEFAULT_FPS, size=DEFAULT_SIZE,
                 quality=DEFAULT_QUALITY, expected_device_id=None, dai=None, cv=None,
                 monotonic=time.monotonic, rotate_180=False):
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
        self.fps = fps
        self.size = (width, height)
        self.quality = quality
        self.expected_device_id = expected_device_id
        self.rotate_180 = bool(rotate_180)  # The camera is mounted upside down.
        self._dai = dai
        self._cv = cv
        self._monotonic = monotonic
        self.status = {
            "camera_ip": self.camera_ip, "output": str(self.output_path), "state": "idle",
            "device_id": None, "published": 0, "throttled": 0, "encode_failures": 0,
            "write_failures": 0, "open_failures": 0, "stalls": 0, "last_error": None,
        }

    def _error(self, state, error):
        self.status["state"] = state
        self.status["last_error"] = str(error)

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

    def run_once(self, shutdown):
        """Open the camera, publish until shutdown, stall, or loss, then close it."""
        dai, cv = self._modules()
        self.status["state"] = "opening"
        device = None
        pipeline = None
        try:
            device = dai.Device(dai.DeviceInfo(self.camera_ip))
            self._check_identity(device)
            pipeline = dai.Pipeline(device)
            camera = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
            output = camera.requestOutput(self.size, type=dai.ImgFrame.Type.BGR888p, fps=self.fps)
            queue = output.createOutputQueue(maxSize=1, blocking=False)
            pipeline.start()
        except OakDeviceMismatch as error:
            self.status["open_failures"] += 1
            self._error("wrong_device", error)
            self._close(pipeline, device)
            raise
        except Exception as error:
            self.status["open_failures"] += 1
            self._error("open_failed", error)
            self._close(pipeline, device)
            return False

        self.status["state"] = "streaming"
        interval = 1.0 / self.fps
        slack = 0.12 * interval
        next_publish = None
        last_frame = self._monotonic()
        try:
            while not shutdown.is_set() and pipeline.isRunning():
                frame = queue.tryGet()
                now = self._monotonic()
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
    args = parser.parse_args(argv)
    try:
        publisher = OakJpegPublisher(args.ip, args.output, args.fps, args.size, args.quality,
                                     args.device_id, rotate_180=args.rotate_180)
        if not args.output.parent.is_dir():
            raise ValueError(f"Output directory does not exist: {args.output.parent}")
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
