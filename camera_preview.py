"""Low-bandwidth camera preview providers for the Pilot server."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import logging
import math
import os
from pathlib import Path
import stat
import threading
import time
from typing import NamedTuple

from roboat.core.sensor_settings import ZED_PROFILES as ZED_EXACT_PROFILES, value_or


_JPEG_MAX_BYTES = 2 * 1024 * 1024
_STALE_AFTER_SECONDS = 2.0
_RATE_WINDOW_SECONDS = 10.0
DEFAULT_PREVIEW_FPS = 30.0
MAX_PREVIEW_FPS = 30.0
# The perception export publishes every captured frame by default (0); a positive value caps the rate.
DEFAULT_EXPORT_FPS = 0.0
MIN_EXPORT_FPS = 1.0
MAX_EXPORT_FPS = 120.0
EXPORT_ENCODINGS = ("raw", "jpeg")
DEFAULT_EXPORT_ENCODING = "raw"
_EXPORT_JPEG_QUALITY = 90
_CAPTURE_CHECK_SECONDS = 2.0
_MIN_CAPTURE_RATE_FRACTION = 0.90
ZED_PROFILES = ("auto", "hd720", "vga")


class ZedMode(NamedTuple):
    family: str
    width: int
    height: int
    fps: float

    def key(self):
        return f"{self.family.upper()}@{self.fps:g}"

    def label(self):
        return f"{self.family.upper()} {self.width}x{self.height}@{self.fps:g}"


_ZED_MODES = (
    ZedMode("hd720", 2560, 720, 60),
    ZedMode("hd720", 2560, 720, 30),
    ZedMode("vga", 1344, 376, 100),
    ZedMode("vga", 1344, 376, 60),
    ZedMode("vga", 1344, 376, 30),
    ZedMode("vga", 1344, 376, 15),
)


def frame_rate(value):
    fps = float(value)
    if not math.isfinite(fps) or fps <= 0:
        raise ValueError("Frame rate must be finite and positive")
    return fps


def preview_rate(value):
    return min(frame_rate(value), MAX_PREVIEW_FPS)


def export_rate(value):
    """0 exports every captured frame; otherwise a cap from MIN_EXPORT_FPS to MAX_EXPORT_FPS."""
    fps = float(value)
    if fps == 0:
        return 0.0
    if not math.isfinite(fps) or not MIN_EXPORT_FPS <= fps <= MAX_EXPORT_FPS:
        raise ValueError(f"Frame export rate must be 0 (every frame) or {MIN_EXPORT_FPS:g} to {MAX_EXPORT_FPS:g} fps")
    return fps


def export_encoding(value):
    if value not in EXPORT_ENCODINGS:
        raise ValueError(f"Frame export encoding must be one of {', '.join(EXPORT_ENCODINGS)}")
    return value


def usb_link_speed(video_device, sysfs=Path("/sys/class/video4linux")):
    """Read the nearest USB device speed, in Mbps, for a resolved /dev/videoN."""
    try:
        device = (sysfs / video_device.name / "device").resolve(strict=True)
    except OSError:
        return None
    for parent in (device, *device.parents):
        try:
            speed = float((parent / "speed").read_text(encoding="ascii").strip())
        except (OSError, ValueError):
            continue
        if math.isfinite(speed) and speed > 0:
            return speed
    return None


def zed_modes(profile, capture_fps, speed):
    if profile in ZED_EXACT_PROFILES:
        modes = list(_ZED_MODES[ZED_EXACT_PROFILES.index(profile):])
    else:
        modes = [mode for mode in _ZED_MODES if profile in ("auto", mode.family)]
    # Stereolabs limits USB 2 operation to VGA at 30 fps.
    if speed is not None and speed <= 480:
        modes = [mode for mode in modes if mode.family == "vga" and mode.fps <= 30]
    if capture_fps is None:
        return modes
    allowed = [mode for mode in modes if mode.fps <= capture_fps]
    if modes and not allowed and profile == "hd720" and capture_fps >= 15:
        allowed.append(modes[-1]._replace(fps=15))
    return allowed


def _left_eye(cv, stereo):
    height, width = stereo.shape[:2]
    width //= 2
    left = stereo[:, :width]
    if width > 1280:
        left = cv.resize(left, (1280, round(height * 1280 / width)), interpolation=cv.INTER_AREA)
    return left


class PreviewFrame(NamedTuple):
    sequence: int
    capture_seconds: float
    jpeg: bytes


class _PreviewStatus:
    def __init__(self, name, source, provider):
        self.name = name
        self.source = source
        self.provider = provider
        self.sequence = 0
        self.capture_seconds = None
        self._capture_times = deque(maxlen=256)
        self._preview_times = deque(maxlen=256)
        self.read_failures = 0
        self.encode_failures = 0
        self.open_failures = 0
        self.throttled_frames = 0
        self.last_error = None
        self.online = False

    @staticmethod
    def _fps(samples, now):
        recent = [sample for sample in samples if now - sample <= _RATE_WINDOW_SECONDS]
        if len(recent) < 2:
            return None
        elapsed = recent[-1] - recent[0]
        return round((len(recent) - 1) / elapsed, 2) if elapsed > 0 else None

    def capture(self, monotonic):
        self._capture_times.append(monotonic)

    def preview(self, monotonic, epoch, jpeg):
        self.sequence += 1
        self.capture_seconds = epoch
        self._preview_times.append(monotonic)
        return PreviewFrame(self.sequence, epoch, jpeg)

    def status(self, jpeg, *, timestamp_source):
        now = time.monotonic()
        age = None if self.capture_seconds is None else max(0.0, time.time() - self.capture_seconds)
        fresh = self.online and jpeg is not None and age is not None and age <= _STALE_AFTER_SECONDS
        return {
            "provider": self.provider,
            "source": self.source,
            "name": self.name,
            "label": self.name,
            "online": self.online,
            "valid": bool(fresh),
            "stale": not fresh,
            "sequence": self.sequence,
            "capture_seconds": self.capture_seconds,
            "timestamp_source": timestamp_source,
            "age_seconds": None if age is None else round(age, 3),
            "capture_fps": self._fps(self._capture_times, now),
            "preview_fps": self._fps(self._preview_times, now),
            "read_failures": self.read_failures,
            "encode_failures": self.encode_failures,
            "open_failures": self.open_failures,
            "dropped_frames": None,
            "dropped_frames_measurable": False,
            "throttled_frames": self.throttled_frames,
            "last_error": self.last_error,
        }


class _PreviewSource:
    def __init__(self, fps):
        self.preview_fps = preview_rate(fps)
        self._clients_lock = threading.Lock()
        self._clients = {}
        self._frame = None

    @contextmanager
    def stream_client(self):
        token = object()
        with self._clients_lock:
            admitted = len(self._clients) < 4
            if admitted:
                self._clients[token] = deque(maxlen=256)
        try:
            yield token if admitted else None
        finally:
            if admitted:
                with self._clients_lock:
                    del self._clients[token]

    def stream_sent(self, token):
        with self._clients_lock:
            self._clients[token].append(time.monotonic())

    def stream_fps(self):
        # Report the fastest active client's actual write rate, not the sum across clients.
        now = time.monotonic()
        with self._clients_lock:
            rates = [_PreviewStatus._fps(samples, now) for samples in self._clients.values()]
        return max((rate for rate in rates if rate is not None), default=None)

    def _fresh_frame(self, after_sequence):
        frame = self._frame
        if (frame is not None and frame.sequence > after_sequence
                and time.time() - frame.capture_seconds <= _STALE_AFTER_SECONDS):
            return frame
        return None

    def jpeg(self):
        frame = self.wait_frame(0, 0)
        return frame.jpeg if frame else None


class CameraPreview(_PreviewSource):
    """Capture one V4L2 stream and retain only its latest JPEG preview."""

    def __init__(self, cv, device, done, name=None, *, preview_fps=DEFAULT_PREVIEW_FPS,
                 capture_fps=None, zed_profile="auto", settings=None,
                 frame_export=None, camera_id=None, export_fps=DEFAULT_EXPORT_FPS,
                 export_encoding=DEFAULT_EXPORT_ENCODING):
        super().__init__(preview_fps)
        self._export = None
        if frame_export is not None:
            self._export = _FrameExport(frame_export, camera_id, export_fps, str(device), export_encoding)
        self._lock = threading.Condition()
        if zed_profile not in ZED_PROFILES:
            raise ValueError(f"Unknown ZED profile: {zed_profile}")
        self._defaults = (zed_profile, None if capture_fps is None else frame_rate(capture_fps), self.preview_fps)
        self._config = self._defaults
        self._reopen = threading.Event()
        self._mode = None
        self._applied_preview_fps = None
        self._fallback_reason = None
        self._usb_speed = None
        self._device = device
        self._done = done
        self._cv = cv
        self._status = _PreviewStatus(name or f"Camera {device}", str(device), "opencv-v4l2")
        if settings is not None:
            self.configure(settings)
        self._thread = threading.Thread(
            target=self._capture, name=f"{self._status.name} preview", daemon=True,
        )
        self._thread.start()

    def configure(self, settings):
        default_profile, default_cap, default_preview = self._defaults
        profile = value_or(settings["profile"], default_profile)
        preview = value_or(settings["preview_fps"], default_preview)
        with self._lock:
            config = (profile, default_cap, preview)
            if config != self._config:
                self._config = config
                self.preview_fps = preview
                self._reopen.set()
                self._reopen = threading.Event()
                self._frame = None
                self._mode = None
                self._applied_preview_fps = None
                self._fallback_reason = None
                self._status.online = False
                self._lock.notify_all()

    def device_present(self):
        try:
            return Path(self._device).exists()
        except OSError:
            return False

    def wait_frame(self, after_sequence, timeout):
        with self._lock:
            return self._lock.wait_for(
                lambda: self._fresh_frame(after_sequence), timeout=timeout,
            )

    def status(self):
        with self._lock:
            frame = self._frame
            snapshot = self._status.status(frame, timestamp_source="host_receive")
            snapshot.update(capture_profile=self._mode.label() if self._mode else None,
                            usb_speed_mbps=self._usb_speed, fallback_reason=self._fallback_reason,
                            preview_limit_fps=self._applied_preview_fps)
            if self._mode is None:
                snapshot["capture_fps"] = None
            if self._export is not None:
                snapshot.update(self._export.counts())
        return snapshot

    def _capture(self):
        cv = self._cv
        while not self._done.is_set():
            with self._lock:
                profile, cap, preview = self._config
                reopen = self._reopen
            try:
                # V4L2 in OpenCV expects a /dev/video device, even when configured by USB port.
                video_device = Path(self._device).resolve(strict=True)
                speed = usb_link_speed(video_device)
                with self._lock:
                    self._usb_speed = speed
                modes = zed_modes(profile, cap, speed)
                if not modes:
                    self._failure("open_failures", "No ZED mode matches the profile, rate limit, and USB speed")
                fallback = None
                if modes and profile in ZED_EXACT_PROFILES and modes[0].key() != profile:
                    fallback = f"{profile} is unavailable at this USB speed or capture rate limit"
                for mode in modes:
                    if self._done.is_set() or reopen.is_set():
                        break
                    self._try_mode(cv, video_device, mode, reopen, preview, cap,
                                   profile in ZED_EXACT_PROFILES, fallback)
                    with self._lock:
                        fallback = self._status.last_error or f"{mode.key()} stopped streaming"
            except OSError as error:
                with self._lock:
                    self._usb_speed = None
                self._failure("open_failures", str(error))
            if not self._done.is_set():
                reopen.wait(2)

    def _try_mode(self, cv, device, mode, reopen, preview, cap, exact, fallback):
        camera = cv.VideoCapture()
        try:
            if camera.open(str(device), cv.CAP_V4L2):
                with ThreadPoolExecutor(max_workers=1, thread_name_prefix="zed-jpeg") as writer:
                    self._read_frames(cv, camera, mode, writer, reopen, preview, cap, exact, fallback)
            else:
                self._failure("open_failures", "Camera could not be opened")
        except Exception as error:
            self._failure("open_failures", str(error))
        finally:
            camera.release()
            with self._lock:
                self._mode = None
                self._applied_preview_fps = None
                self._fallback_reason = None
                self._status.online = False
                self._frame = None
                self._status._capture_times.clear()
                self._status._preview_times.clear()

    def _failure(self, kind, error):
        with self._lock:
            setattr(self._status, kind, getattr(self._status, kind) + 1)
            self._status.last_error = error or kind

    def _read_frames(self, cv, camera, mode, writer, reopen, preview, cap, exact, fallback):
        camera.set(cv.CAP_PROP_FRAME_WIDTH, mode.width)
        camera.set(cv.CAP_PROP_FRAME_HEIGHT, mode.height)
        camera.set(cv.CAP_PROP_FPS, mode.fps)
        reported_fps = camera.get(cv.CAP_PROP_FPS)
        minimum_fps = mode.fps * _MIN_CAPTURE_RATE_FRACTION
        maximum_fps = mode.fps if exact else cap
        if (0 < reported_fps < minimum_fps or
                maximum_fps is not None and reported_fps > maximum_fps + 0.01):
            self._failure("open_failures", f"{mode.label()} negotiated {reported_fps:g} fps")
            return
        interval = 1.0 / preview
        next_preview = None
        pending = None
        window_start, window_frames = None, 0
        while not (self._done.is_set() or reopen.is_set()):
            try:
                ok, stereo = camera.read()
            except Exception as error:
                self._failure("read_failures", str(error))
                return
            if not ok:
                if not self._done.is_set():
                    self._failure("read_failures", "Camera read failed")
                return
            if stereo.shape[:2] != (mode.height, mode.width):
                self._failure("read_failures", f"{mode.label()} returned an unexpected frame size")
                return
            monotonic = time.monotonic()
            epoch = time.time()
            with self._lock:
                self._status.capture(monotonic)
            if window_start is None:
                window_start = monotonic
                continue
            window_frames += 1
            elapsed = monotonic - window_start
            if elapsed >= _CAPTURE_CHECK_SECONDS:
                measured = window_frames / elapsed
                # A frame on the window boundary can shift the measured count by one.
                if measured < minimum_fps or (cap is not None and window_frames > cap * elapsed + 1):
                    self._failure("read_failures", f"{mode.label()} delivered {measured:.1f} fps")
                    return
                window_start, window_frames = monotonic, 0
                with self._lock:
                    if reopen.is_set():
                        return
                    if self._mode is None:
                        self._status.last_error = None
                    self._mode = mode
                    self._applied_preview_fps = preview
                    self._fallback_reason = fallback
                    self._status.online = True
            if self._mode is None:
                continue
            if self._export is not None:
                self._export.offer(cv, stereo, monotonic, epoch, mode)
            if ((next_preview is not None and monotonic + 1e-9 < next_preview)
                    or (pending is not None and not pending.done())):
                with self._lock:
                    self._status.throttled_frames += 1
                continue
            next_preview = monotonic + interval
            pending = writer.submit(self._encode_preview, cv, stereo, monotonic, epoch, reopen)

    def _encode_preview(self, cv, stereo, monotonic, epoch, reopen):
        try:
            left = _left_eye(cv, stereo)
            ok, jpeg = cv.imencode(".jpg", left, [cv.IMWRITE_JPEG_QUALITY, 70])
            if not ok or jpeg is None:
                raise ValueError("JPEG encoding failed")
            payload = jpeg.tobytes()
            if not payload.startswith(b"\xff\xd8") or not payload.endswith(b"\xff\xd9"):
                raise ValueError("OpenCV returned invalid JPEG data")
        except Exception as error:
            self._failure("encode_failures", str(error))
            return
        with self._lock:
            if reopen.is_set():
                return
            self._frame = self._status.preview(monotonic, epoch, payload)
            self._status.last_error = None
            self._lock.notify_all()


class SharedJpegPreview(_PreviewSource):
    """Serve a JPEG atomically published by an external camera owner."""

    def __init__(self, path, name, *, network_address=None, preview_fps=DEFAULT_PREVIEW_FPS):
        super().__init__(preview_fps)
        self._path = Path(path)
        self._network_address = network_address
        self._lock = threading.Lock()
        self._next_stream_check = 0.0
        self._signature = None
        self._status = _PreviewStatus(name, str(self._path), "shared-jpeg")

    def _refresh(self):
        try:
            before = self._path.stat()
            if not stat.S_ISREG(before.st_mode) or before.st_size < 4:
                self._failure("read_failures", "JPEG file is empty or incomplete")
                return
            if before.st_size > _JPEG_MAX_BYTES:
                self._failure("read_failures", "JPEG file exceeds 2 MiB limit")
                return
            signature = (before.st_ino, before.st_mtime_ns, before.st_size)
            if signature == self._signature:
                self._status.online = True
                self._status.last_error = None
                return
            with self._path.open("rb") as stream:
                # An atomic replace after open leaves this descriptor on a complete older file.
                before = os.fstat(stream.fileno())
                payload = stream.read(_JPEG_MAX_BYTES + 1)
                after = os.fstat(stream.fileno())
            signature = (before.st_ino, before.st_mtime_ns, before.st_size)
            if before.st_size > _JPEG_MAX_BYTES or len(payload) != before.st_size:
                self._failure("read_failures", "JPEG size changed or exceeds 2 MiB limit")
                return
            if (after.st_ino, after.st_mtime_ns, after.st_size) != signature:
                self._failure("read_failures", "JPEG changed while being read")
                return
            if not payload.startswith(b"\xff\xd8") or not payload.endswith(b"\xff\xd9"):
                self._failure("read_failures", "File is not a complete JPEG")
                return
        except OSError as error:
            self._failure("read_failures", str(error))
            return

        if signature != self._signature:
            self._frame = self._status.preview(time.monotonic(), after.st_mtime, payload)
        self._signature = signature
        self._status.online = True
        self._status.last_error = None

    def _failure(self, kind, error):
        setattr(self._status, kind, getattr(self._status, kind) + 1)
        self._status.last_error = error
        self._status.online = False

    def jpeg(self):
        with self._lock:
            self._refresh()
            frame = self._fresh_frame(0) if self._status.online else None
        return frame.jpeg if frame else None

    def wait_frame(self, after_sequence, timeout):
        deadline = time.monotonic() + timeout
        interval = 1.0 / self.preview_fps
        while True:
            with self._lock:
                now = time.monotonic()
                if now >= self._next_stream_check:
                    self._refresh()
                    self._next_stream_check = now + interval
                frame = self._fresh_frame(after_sequence) if self._status.online else None
                delay = min(deadline, self._next_stream_check) - time.monotonic()
            if frame is not None or time.monotonic() >= deadline:
                return frame
            if delay > 0:
                time.sleep(delay)

    def status(self):
        with self._lock:
            self._refresh()
            snapshot = self._status.status(self._frame, timestamp_source="file_mtime")
        if self._network_address is not None:
            snapshot["network_address"] = self._network_address
        return snapshot


def _c_contiguous(frame):
    """The frame itself when its rows are already contiguous in memory, else a contiguous copy."""
    flags = getattr(frame, "flags", None)
    if flags is not None and not flags["C_CONTIGUOUS"]:
        return frame.copy()
    return frame


class _FrameExport:
    """Publish full side-by-side frames for perception without slowing capture or the preview.

    By default every captured frame is offered and written raw (bgr24), so
    perception gets the newest frame with no encode or decode. One dedicated
    worker writes; a frame that arrives while the previous write is still
    running is skipped and counted (the newest frame wins), so a slow disk or
    encoder can never hold up capture, and a failure only increments a counter.
    """

    def __init__(self, path, camera_id, fps, source, encoding=DEFAULT_EXPORT_ENCODING):
        from roboat.perception import frames

        self._frames = frames
        self.path = Path(path)
        self.camera_id = camera_id or self.path.stem
        fps = export_rate(fps)
        self.interval = None if fps == 0 else 1.0 / fps
        self.encoding = export_encoding(encoding)
        self.source = source
        self._lock = threading.Lock()
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="zed-export")
        self._pending = None
        self._next = None
        self._sequence = 0
        self._last_failure = None
        self.exported_frames = 0
        self.export_skipped = 0
        self.export_failures = 0

    def counts(self):
        with self._lock:
            return {"exported_frames": self.exported_frames, "export_skipped": self.export_skipped,
                    "export_failures": self.export_failures}

    def offer(self, cv, stereo, monotonic, epoch, mode):
        """Called from the capture loop; returns at once in every case."""
        if self.interval is not None:
            if self._next is not None and monotonic + 1e-9 < self._next:
                return
            self._next = monotonic + self.interval
        if self._pending is not None and not self._pending.done():
            with self._lock:
                self.export_skipped += 1
            return
        try:
            self._pending = self._executor.submit(self._write, cv, stereo, epoch, mode.label())
        except RuntimeError as error:
            self._failed(error)

    def _write(self, cv, stereo, epoch, mode_label):
        try:
            height, width = stereo.shape[:2]
            header = {"camera": self.camera_id, "sequence": self._sequence + 1, "capture_seconds": epoch,
                      "width": int(width), "height": int(height), "layout": "side_by_side",
                      "mode": mode_label, "source": self.source}
            if self.encoding == "raw":
                header["encoding"] = "bgr24"
                payload = memoryview(_c_contiguous(stereo))
            else:
                ok, jpeg = cv.imencode(".jpg", stereo, [cv.IMWRITE_JPEG_QUALITY, _EXPORT_JPEG_QUALITY])
                if not ok or jpeg is None:
                    raise ValueError("JPEG encoding failed")
                payload = memoryview(jpeg)
            self._frames.write_frame(self.path, header, payload)
            self._sequence += 1
        except Exception as error:
            self._failed(error)
            return
        with self._lock:
            self.exported_frames += 1
            self._last_failure = None

    def _failed(self, error):
        # Temporary file names make each OSError message unique, so repeats are judged by kind.
        kind = (type(error), getattr(error, "errno", None))
        with self._lock:
            self.export_failures += 1
            repeated = kind == self._last_failure
            self._last_failure = kind
        if not repeated:
            logging.getLogger(__name__).warning("%s frame export failed: %s", self.camera_id,
                                                str(error) or type(error).__name__)
