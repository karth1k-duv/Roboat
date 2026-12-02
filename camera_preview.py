"""Capture low-bandwidth previews from ZED stereo cameras over V4L2."""

from pathlib import Path
import threading
import time


class CameraPreview:
    def __init__(self, cv, device, done):
        self._frame = None
        threading.Thread(
            target=self._capture, args=(cv, device, done), name=f"Camera {device}", daemon=True,
        ).start()

    def jpeg(self):
        frame = self._frame
        if frame is not None and time.monotonic() - frame[0] < 2:
            return frame[1]
        return None

    def _capture(self, cv, device, done):
        while not done.is_set():
            camera = cv.VideoCapture()
            try:
                # V4L2 in OpenCV expects a /dev/video device, even when configured by USB port.
                video_device = Path(device).resolve(strict=True)
                if camera.open(str(video_device), cv.CAP_V4L2):
                    self._read_frames(cv, camera, done)
            except (OSError, cv.error):
                pass
            finally:
                self._frame = None
                camera.release()
            done.wait(2)

    def _read_frames(self, cv, camera, done):
        camera.set(cv.CAP_PROP_FRAME_WIDTH, 1344)
        camera.set(cv.CAP_PROP_FRAME_HEIGHT, 376)
        camera.set(cv.CAP_PROP_FPS, 15)
        next_preview = 0
        while not done.is_set():
            ok, stereo = camera.read()
            if not ok:
                return
            now = time.monotonic()
            if now < next_preview:
                continue
            # The USB stream puts the left and right lens images side by side.
            left = stereo[:, :stereo.shape[1] // 2]
            ok, jpeg = cv.imencode(".jpg", left, [cv.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                self._frame = now, jpeg.tobytes()
            next_preview = now + 0.4
