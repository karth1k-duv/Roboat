"""Low-bandwidth camera preview providers for the Pilot server."""

from collections import deque
from pathlib import Path
import threading
import time


_JPEG_MAX_BYTES = 2 * 1024 * 1024
_STALE_AFTER_SECONDS = 2.0
_RATE_WINDOW_SECONDS = 10.0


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

    def capture(self, monotonic, epoch):
        self.sequence += 1
        self.capture_seconds = epoch
        self._capture_times.append(monotonic)

    def preview(self, monotonic):
        self._preview_times.append(monotonic)

    def status(self, jpeg, *, timestamp_source="capture"):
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


class CameraPreview:
    """Capture one V4L2 stream and retain only its latest JPEG preview."""

    def __init__(self, cv, device, done, name=None):
        self._frame = None
        self._lock = threading.Lock()
        self._device = device
        self._done = done
        self._cv = cv
        self._status = _PreviewStatus(name or f"Camera {device}", str(device), "opencv-v4l2")
        self._thread = threading.Thread(
            target=self._capture, name=f"{self._status.name} preview", daemon=True,
        )
        self._thread.start()

    def jpeg(self):
        with self._lock:
            frame = self._frame
        if frame is not None and time.time() - frame[0] <= _STALE_AFTER_SECONDS:
            return frame[1]
        return None

    def status(self):
        with self._lock:
            frame = self._frame
            snapshot = self._status.status(frame[1] if frame else None)
        return snapshot

    def _capture(self):
        cv = self._cv
        while not self._done.is_set():
            camera = cv.VideoCapture()
            try:
                # V4L2 in OpenCV expects a /dev/video device, even when configured by USB port.
                video_device = Path(self._device).resolve(strict=True)
                if camera.open(str(video_device), cv.CAP_V4L2):
                    with self._lock:
                        self._status.online = True
                        self._status.last_error = None
                    self._read_frames(cv, camera)
                else:
                    self._failure("open_failures", "Camera could not be opened")
            except Exception as error:
                self._failure("open_failures", str(error))
            finally:
                with self._lock:
                    self._status.online = False
                    self._frame = None
                camera.release()
            self._done.wait(2)

    def _failure(self, kind, error):
        with self._lock:
            setattr(self._status, kind, getattr(self._status, kind) + 1)
            self._status.last_error = error or kind

    def _read_frames(self, cv, camera):
        camera.set(cv.CAP_PROP_FRAME_WIDTH, 1344)
        camera.set(cv.CAP_PROP_FRAME_HEIGHT, 376)
        camera.set(cv.CAP_PROP_FPS, 15)
        next_preview = 0
        while not self._done.is_set():
            try:
                ok, stereo = camera.read()
            except Exception as error:
                self._failure("read_failures", str(error))
                return
            if not ok:
                if not self._done.is_set():
                    self._failure("read_failures", "Camera read failed")
                return
            monotonic = time.monotonic()
            epoch = time.time()
            with self._lock:
                self._status.capture(monotonic, epoch)
            if monotonic < next_preview:
                with self._lock:
                    self._status.throttled_frames += 1
                continue
            try:
                # The USB stream puts the left and right lens images side by side.
                left = stereo[:, :stereo.shape[1] // 2]
                ok, jpeg = cv.imencode(".jpg", left, [cv.IMWRITE_JPEG_QUALITY, 70])
            except Exception as error:
                self._failure("encode_failures", str(error))
                next_preview = monotonic + 0.4
                continue
            if ok and jpeg is not None:
                payload = jpeg.tobytes()
                if payload.startswith(b"\xff\xd8") and payload.endswith(b"\xff\xd9"):
                    with self._lock:
                        self._frame = epoch, payload
                        self._status.preview(monotonic)
                        self._status.last_error = None
                else:
                    self._failure("encode_failures", "OpenCV returned invalid JPEG data")
            else:
                self._failure("encode_failures", "JPEG encoding failed")
            next_preview = monotonic + 0.4


class SharedJpegPreview:
    """Serve a JPEG atomically published by an external camera owner."""

    def __init__(self, path, name, *, network_address=None):
        self._path = Path(path)
        self._name = name
        self._network_address = network_address
        self._lock = threading.Lock()
        self._frame = None
        self._signature = None
        self._status = _PreviewStatus(name, str(self._path), "shared-jpeg")

    def _refresh(self):
        try:
            before = self._path.stat()
            if before.st_size < 4:
                self._failure("read_failures", "JPEG file is empty or incomplete")
                return
            if before.st_size > _JPEG_MAX_BYTES:
                self._failure("read_failures", "JPEG file exceeds 2 MiB limit")
                return
            signature = (before.st_mtime_ns, before.st_size)
            if signature == self._signature:
                return
            payload = self._path.read_bytes()
            after = self._path.stat()
            if (after.st_mtime_ns, after.st_size) != signature or len(payload) != before.st_size:
                self._failure("read_failures", "JPEG changed while being read")
                return
            if not payload.startswith(b"\xff\xd8") or not payload.endswith(b"\xff\xd9"):
                self._failure("read_failures", "File is not a complete JPEG")
                return
        except OSError as error:
            self._failure("read_failures", str(error))
            return

        now = time.monotonic()
        capture_seconds = after.st_mtime
        with self._lock:
            if signature != self._signature:
                if self._status.sequence:
                    self._status.preview(now)
                self._status.sequence += 1
                self._status.capture_seconds = capture_seconds
                self._frame = capture_seconds, payload
                self._signature = signature
                self._status.online = True
                self._status.last_error = None

    def _failure(self, kind, error):
        with self._lock:
            setattr(self._status, kind, getattr(self._status, kind) + 1)
            self._status.last_error = error
            if kind == "read_failures":
                self._status.online = False

    def jpeg(self):
        self._refresh()
        with self._lock:
            frame = self._frame
        if frame is not None and time.time() - frame[0] <= _STALE_AFTER_SECONDS:
            return frame[1]
        return None

    def status(self):
        self._refresh()
        with self._lock:
            frame = self._frame
            snapshot = self._status.status(frame[1] if frame else None, timestamp_source="file_mtime")
        if self._network_address is not None:
            snapshot["network_address"] = self._network_address
        return snapshot
