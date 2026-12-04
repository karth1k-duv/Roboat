"""Own both ZED 2i cameras with the ZED SDK and publish previews and depth as files.

Pilot reads the files the same way it reads the OAK provider (``--zed-sdk-dir``), so the SDK is
the single owner of each camera. For each camera NAME this writes, atomically:

- ``NAME.jpg`` and ``NAME.json``: left-eye preview at most ``--preview-fps``, with the active
  profile and the measured SDK grab rate.
- ``NAME-depth.jpg`` and ``NAME-depth.json``: a colorized depth image and depth statistics at
  most ``--depth-fps``, in the same schema as the OAK depth provider.

Cameras are matched by their V4L2 device path (the ``/dev/v4l/by-path`` links Pilot used), so
``zed1`` and ``zed2`` keep the same physical ports. Nothing here commands motors.
"""

import argparse
import json
import logging
import math
import os
from pathlib import Path
import signal
import threading
import time

from roboat.sensors.oak_preview import _write_atomic, write_jpeg_atomic

LOG = logging.getLogger("zed_sdk_preview")
SCHEMA_VERSION = 1
RESOLUTIONS = {"VGA": (672, 376), "HD720": (1280, 720), "HD1080": (1920, 1080)}
DEPTH_RANGE_M = (0.3, 20.0)
RETRY_SECONDS = 5.0


def depth_stats(depth, width, height):
    """Return min/median/max/center (meters) and the valid fraction of a depth array."""
    import numpy as np

    values = np.asarray(depth, dtype=np.float32)
    finite = values[np.isfinite(values) & (values > 0)]
    center = values[height // 2, width // 2] if values.ndim == 2 else float("nan")
    stats = {
        "valid_fraction": round(float(finite.size) / float(values.size), 4) if values.size else 0.0,
        "min_m": None, "median_m": None, "max_m": None,
        "center_depth_m": round(float(center), 3) if math.isfinite(center) and center > 0 else None,
    }
    if finite.size:
        stats.update(min_m=round(float(finite.min()), 3), median_m=round(float(np.median(finite)), 3),
                     max_m=round(float(finite.max()), 3))
    return stats


def colorize_depth(cv, depth):
    """Map depth meters to a colored 8-bit image; invalid pixels are black."""
    import numpy as np

    values = np.asarray(depth, dtype=np.float32)
    near, far = DEPTH_RANGE_M
    valid = np.isfinite(values) & (values > 0)
    scaled = np.zeros(values.shape, dtype=np.uint8)
    clipped = np.clip(values[valid], near, far)
    scaled[valid] = (255 - (clipped - near) * 255.0 / (far - near)).astype(np.uint8)
    colored = cv.applyColorMap(scaled, cv.COLORMAP_TURBO)
    colored[~valid] = 0
    return colored


def match_camera_id(sl, video_path):
    """Return the SDK camera id whose /dev/videoN matches a by-path V4L2 link."""
    target = os.path.realpath(video_path)
    for device in sl.Camera.get_device_list():
        path = getattr(device, "path", "") or ""
        if path and os.path.realpath(path) == target:
            return device.id
    raise OSError(f"No ZED SDK device at {video_path} ({target})")


class ZedPublisher:
    def __init__(self, name, video_path, output_dir, *, resolution, fps, depth_mode, depth_fps,
                 preview_fps, quality, done):
        self.name = name
        self.video_path = video_path
        self.output_dir = Path(output_dir)
        self.resolution = resolution
        self.fps = fps
        self.depth_mode = depth_mode
        self.depth_fps = depth_fps
        self.preview_fps = preview_fps
        self.quality = quality
        self.done = done
        self.state = None

    def _status(self, **fields):
        record = {"schema_version": SCHEMA_VERSION, "source": f"{self.name} ZED SDK",
                  "updated_seconds": time.time(), **fields}
        _write_atomic(self.output_dir / f"{self.name}.json", (json.dumps(record) + "\n").encode())

    def _log_state(self, state, detail=""):
        if state != self.state:
            LOG.warning("%s %s %s", self.name, state, detail)
            self.state = state

    def run(self):
        while not self.done.is_set():
            try:
                self._session()
            except Exception as error:  # noqa: BLE001 - keep retrying one camera without killing the other
                self._log_state("unavailable", f"{type(error).__name__}: {error}")
                try:
                    self._status(state="unavailable", last_error=f"{type(error).__name__}: {error}")
                except OSError:
                    pass
            self.done.wait(RETRY_SECONDS)

    def _session(self):
        import cv2 as cv
        import pyzed.sl as sl

        camera = sl.Camera()
        init = sl.InitParameters()
        init.set_from_camera_id(match_camera_id(sl, self.video_path))
        init.camera_resolution = getattr(sl.RESOLUTION, self.resolution)
        init.camera_fps = self.fps
        init.depth_mode = getattr(sl.DEPTH_MODE, self.depth_mode)
        init.coordinate_units = sl.UNIT.METER
        init.depth_minimum_distance = DEPTH_RANGE_M[0]
        init.depth_maximum_distance = DEPTH_RANGE_M[1]
        error = camera.open(init)
        if error != sl.ERROR_CODE.SUCCESS:
            raise OSError(f"open failed: {error}")
        info = camera.get_camera_information().camera_configuration
        width, height = info.resolution.width, info.resolution.height
        profile = f"SDK {self.resolution} {width}x{height}@{int(info.fps)} {self.depth_mode}"
        self._log_state("streaming", profile)
        runtime = sl.RuntimeParameters()
        image, depth = sl.Mat(), sl.Mat()
        grabs, window_start, grab_fps = 0, time.monotonic(), None
        next_preview = next_depth = 0.0
        try:
            while not self.done.is_set():
                if camera.grab(runtime) != sl.ERROR_CODE.SUCCESS:
                    raise OSError("grab failed")
                now = time.monotonic()
                grabs += 1
                if now - window_start >= 1.0:
                    grab_fps, grabs, window_start = round(grabs / (now - window_start), 2), 0, now
                if now >= next_preview:
                    next_preview = now + 1.0 / self.preview_fps
                    camera.retrieve_image(image, sl.VIEW.LEFT)
                    frame = cv.cvtColor(image.get_data(), cv.COLOR_BGRA2BGR)
                    ok, encoded = cv.imencode(".jpg", frame, [cv.IMWRITE_JPEG_QUALITY, self.quality])
                    if ok:
                        write_jpeg_atomic(self.output_dir / f"{self.name}.jpg", encoded.tobytes())
                    self._status(state="streaming", capture_profile=profile, capture_fps=grab_fps,
                                 usb_speed_mbps=None, fallback_reason=None)
                if self.depth_fps > 0 and now >= next_depth:
                    next_depth = now + 1.0 / self.depth_fps
                    camera.retrieve_measure(depth, sl.MEASURE.DEPTH)
                    values = depth.get_data()
                    captured = time.time()
                    ok, encoded = cv.imencode(".jpg", colorize_depth(cv, values), [cv.IMWRITE_JPEG_QUALITY, 80])
                    if ok:
                        write_jpeg_atomic(self.output_dir / f"{self.name}-depth.jpg", encoded.tobytes())
                    record = {
                        "schema_version": SCHEMA_VERSION, "capture_seconds": captured,
                        "time_source": "host_receive", "depth_units": "meters",
                        "width": int(width), "height": int(height), "rotate_180": False,
                        **depth_stats(values, int(width), int(height)),
                        "capture_profile": profile, "capture_fps": grab_fps,
                    }
                    _write_atomic(self.output_dir / f"{self.name}-depth.json",
                                  (json.dumps(record, allow_nan=False) + "\n").encode())
        finally:
            camera.close()


def parse_camera(value):
    name, separator, path = value.partition("=")
    if not separator or not name.isidentifier() or not path:
        raise argparse.ArgumentTypeError("Use NAME=/dev/v4l/by-path/...-video-index0")
    return name, path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--camera", type=parse_camera, action="append", required=True,
                        help="NAME=V4L2 path, e.g. zed1=/dev/v4l/by-path/...-video-index0 (repeatable)")
    parser.add_argument("--resolution", choices=tuple(RESOLUTIONS), default="VGA")
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--depth-mode", default="NEURAL_LIGHT")
    parser.add_argument("--depth-fps", type=float, default=5.0)
    parser.add_argument("--preview-fps", type=float, default=15.0)
    parser.add_argument("--quality", type=int, default=80)
    args = parser.parse_args(argv)
    if not 0 < args.preview_fps <= 30 or not 0 <= args.depth_fps <= 30 or not 1 <= args.quality <= 100:
        parser.error("Use preview fps in (0, 30], depth fps in [0, 30] and quality 1-100.")
    logging.basicConfig(level=logging.WARNING, format="%(message)s")
    args.output_dir.mkdir(parents=True, exist_ok=True)
    done = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: done.set())
    publishers = [ZedPublisher(name, path, args.output_dir, resolution=args.resolution, fps=args.fps,
                               depth_mode=args.depth_mode, depth_fps=args.depth_fps,
                               preview_fps=args.preview_fps, quality=args.quality, done=done)
                  for name, path in args.camera]
    threads = [threading.Thread(target=publisher.run, name=publisher.name, daemon=True) for publisher in publishers]
    for thread in threads:
        thread.start()
    try:
        while not done.wait(1.0):
            pass
    except KeyboardInterrupt:
        done.set()
    for thread in threads:
        thread.join(timeout=5)


if __name__ == "__main__":
    main()
