"""Low-bandwidth camera preview providers for the Pilot server."""

from collections import deque
from contextlib import contextmanager
import math
import os
from pathlib import Path
import stat
import threading
import time
from typing import NamedTuple


_JPEG_MAX_BYTES = 2 * 1024 * 1024
_STALE_AFTER_SECONDS = 2.0
_RATE_WINDOW_SECONDS = 10.0
DEFAULT_PREVIEW_FPS = 30.0
MAX_PREVIEW_FPS = 30.0
DEFAULT_CAPTURE_FPS = 30.0
FALLBACK_CAPTURE_FPS = 15.0
_CAPTURE_CHECK_SECONDS = 2.0
_MIN_CAPTURE_RATE_FRACTION = 0.90


def frame_rate(value):
    fps = float(value)
    if not math.isfinite(fps) or fps <= 0:
        raise ValueError("Frame rate must be finite and positive")
    return fps


def preview_rate(value):
    return min(frame_rate(value), MAX_PREVIEW_FPS)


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
                 capture_fps=DEFAULT_CAPTURE_FPS):
        super().__init__(preview_fps)
        self._lock = threading.Condition()
        self._capture_fps = frame_rate(capture_fps)
        self._device = device
        self._done = done
        self._cv = cv
        self._status = _PreviewStatus(name or f"Camera {device}", str(device), "opencv-v4l2")
        self._thread = threading.Thread(
            target=self._capture, name=f"{self._status.name} preview", daemon=True,
        )
        self._thread.start()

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
        return snapshot

    def _capture(self):
        cv = self._cv
        capture_fps = preferred_fps = self._capture_fps
        while not self._done.is_set():
            camera = cv.VideoCapture()
            try:
                # V4L2 in OpenCV expects a /dev/video device, even when configured by USB port.
                video_device = Path(self._device).resolve(strict=True)
                if camera.open(str(video_device), cv.CAP_V4L2):
                    self._read_frames(cv, camera, capture_fps)
                else:
                    self._failure("open_failures", "Camera could not be opened")
            except Exception as error:
                self._failure("open_failures", str(error))
            finally:
                with self._lock:
                    # Keep a working fallback across reconnects, but retry the
                    # requested mode if neither rate could produce any frames.
                    if self._status._capture_times:
                        preferred_fps = capture_fps
                    self._status.online = False
                    self._frame = None
                    self._status._capture_times.clear()
                    self._status._preview_times.clear()
                camera.release()
            if capture_fps > FALLBACK_CAPTURE_FPS:
                capture_fps = FALLBACK_CAPTURE_FPS
                continue
            capture_fps = preferred_fps
            self._done.wait(2)

    def _failure(self, kind, error):
        with self._lock:
            setattr(self._status, kind, getattr(self._status, kind) + 1)
            self._status.last_error = error or kind

    def _read_frames(self, cv, camera, capture_fps):
        camera.set(cv.CAP_PROP_FRAME_WIDTH, 1344)
        camera.set(cv.CAP_PROP_FRAME_HEIGHT, 376)
        camera.set(cv.CAP_PROP_FPS, capture_fps)
        reported_fps = camera.get(cv.CAP_PROP_FPS)
        minimum_fps = capture_fps * _MIN_CAPTURE_RATE_FRACTION
        fast = capture_fps > FALLBACK_CAPTURE_FPS
        if fast and 0 < reported_fps < minimum_fps:
            return
        with self._lock:
            self._status.online = True
            self._status.last_error = None
        interval = 1.0 / self.preview_fps
        slack = 0.12 * interval
        next_preview = None
        window_start, window_frames = None, 0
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
                self._status.capture(monotonic)
            if fast:
                if window_start is None:
                    window_start = monotonic
                else:
                    window_frames += 1
                    elapsed = monotonic - window_start
                    if elapsed >= _CAPTURE_CHECK_SECONDS:
                        if window_frames / elapsed < minimum_fps:
                            return
                        window_start, window_frames = monotonic, 0
            if next_preview is not None and monotonic < next_preview - slack:
                with self._lock:
                    self._status.throttled_frames += 1
                continue
            next_preview = (monotonic + interval if next_preview is None
                            else max(next_preview + interval, monotonic + interval - slack))
            try:
                # The USB stream puts the left and right lens images side by side.
                left = stereo[:, :stereo.shape[1] // 2]
                ok, jpeg = cv.imencode(".jpg", left, [cv.IMWRITE_JPEG_QUALITY, 70])
            except Exception as error:
                self._failure("encode_failures", str(error))
                continue
            if ok and jpeg is not None:
                payload = jpeg.tobytes()
                if payload.startswith(b"\xff\xd8") and payload.endswith(b"\xff\xd9"):
                    with self._lock:
                        self._frame = self._status.preview(monotonic, epoch, payload)
                        self._status.last_error = None
                        self._lock.notify_all()
                else:
                    self._failure("encode_failures", "OpenCV returned invalid JPEG data")
            else:
                self._failure("encode_failures", "JPEG encoding failed")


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
