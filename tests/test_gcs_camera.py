import tempfile
import threading
import time
import unittest
from pathlib import Path

from camera_preview import CameraPreview, SharedJpegPreview


JPEG = b"\xff\xd8mock-jpeg\xff\xd9"
NEW_JPEG = b"\xff\xd8mock-new-jpeg\xff\xd9"


class _Frame:
    shape = (2, 4, 3)

    def __getitem__(self, _key):
        return self


class _Camera:
    def __init__(self, done, *, fail_read=False):
        self.done = done
        self.fail_read = fail_read
        self.open_count = 0
        self.release_count = 0

    def open(self, *_args):
        self.open_count += 1
        return True

    def set(self, *_args):
        return True

    def read(self):
        time.sleep(0.01)
        if self.done.is_set() or self.fail_read:
            return False, None
        return True, _Frame()

    def release(self):
        self.release_count += 1


class _CV:
    CAP_V4L2 = 1
    CAP_PROP_FRAME_WIDTH = 2
    CAP_PROP_FRAME_HEIGHT = 3
    CAP_PROP_FPS = 4
    IMWRITE_JPEG_QUALITY = 5
    error = RuntimeError

    def __init__(self, done, *, fail_read=False, fail_encode=False):
        self.done = done
        self.fail_read = fail_read
        self.fail_encode = fail_encode
        self.cameras = []
        self.encode_count = 0

    def VideoCapture(self):
        camera = _Camera(self.done, fail_read=self.fail_read)
        self.cameras.append(camera)
        return camera

    def imencode(self, _extension, _frame, _options):
        if self.fail_encode:
            return False, None
        return True, type("Encoded", (), {"tobytes": lambda self: JPEG})()


class CameraPreviewTest(unittest.TestCase):
    def wait_for(self, predicate, timeout=2):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.01)
        self.fail("condition was not reached before timeout")

    def test_camera_preview_has_one_capture_and_reports_rates_and_throttling(self):
        with tempfile.TemporaryDirectory() as directory:
            device = Path(directory) / "video0"
            device.touch()
            done = threading.Event()
            cv = _CV(done)
            preview = CameraPreview(cv, device, done, name="ZED 1")
            try:
                self.wait_for(lambda: preview.status()["preview_fps"] is not None)
                status = preview.status()
                self.assertEqual(preview.jpeg(), JPEG)
                self.assertEqual(status["name"], "ZED 1")
                self.assertEqual(status["source"], str(device))
                self.assertEqual(status["provider"], "opencv-v4l2")
                self.assertTrue(status["valid"])
                self.assertIsInstance(status["capture_seconds"], float)
                self.assertGreater(status["sequence"], 1)
                self.assertIsInstance(status["capture_fps"], float)
                self.assertIsInstance(status["preview_fps"], float)
                self.assertGreater(status["throttled_frames"], 0)
                self.assertIsNone(status["dropped_frames"])
                self.assertFalse(status["dropped_frames_measurable"])
                self.assertEqual(len(cv.cameras), 1)
                self.assertEqual(cv.cameras[0].open_count, 1)
            finally:
                done.set()
                preview._thread.join(timeout=1)

    def test_camera_read_failure_is_reported(self):
        with tempfile.TemporaryDirectory() as directory:
            device = Path(directory) / "video0"
            device.touch()
            done = threading.Event()
            preview = CameraPreview(_CV(done, fail_read=True), device, done, name="ZED 2")
            try:
                self.wait_for(lambda: preview.status()["read_failures"] > 0)
                status = preview.status()
                self.assertFalse(status["valid"])
                self.assertTrue(status["stale"])
                self.assertEqual(status["last_error"], "Camera read failed")
            finally:
                done.set()
                preview._thread.join(timeout=1)

    def test_camera_encode_failure_is_reported(self):
        with tempfile.TemporaryDirectory() as directory:
            device = Path(directory) / "video0"
            device.touch()
            done = threading.Event()
            preview = CameraPreview(_CV(done, fail_encode=True), device, done, name="ZED 1")
            try:
                self.wait_for(lambda: preview.status()["encode_failures"] > 0)
                status = preview.status()
                self.assertFalse(status["valid"])
                self.assertEqual(status["last_error"], "JPEG encoding failed")
            finally:
                done.set()
                preview._thread.join(timeout=1)


class SharedJpegPreviewTest(unittest.TestCase):
    def test_reads_only_valid_latest_jpeg_and_reports_file_timestamp(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "oak-preview.jpg"
            path.write_bytes(JPEG)
            preview = SharedJpegPreview(path, "OAK-D Pro W", network_address="192.0.2.10")
            self.assertEqual(preview.jpeg(), JPEG)
            status = preview.status()
            self.assertEqual(status["name"], "OAK-D Pro W")
            self.assertEqual(status["provider"], "shared-jpeg")
            self.assertEqual(status["network_address"], "192.0.2.10")
            self.assertEqual(status["timestamp_source"], "file_mtime")
            self.assertTrue(status["valid"])
            self.assertEqual(status["sequence"], 1)

            time.sleep(0.002)
            path.write_bytes(NEW_JPEG)
            self.assertEqual(preview.jpeg(), NEW_JPEG)
            self.assertEqual(preview.status()["sequence"], 2)

    def test_rejects_invalid_and_oversized_files(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "oak-preview.jpg"
            preview = SharedJpegPreview(path, "OAK-D Pro W")
            path.write_bytes(b"not a jpeg")
            self.assertIsNone(preview.jpeg())
            self.assertIn("complete JPEG", preview.status()["last_error"])

            path.write_bytes(b"\xff\xd8" + b"x" * (2 * 1024 * 1024) + b"\xff\xd9")
            self.assertIsNone(preview.jpeg())
            self.assertIn("2 MiB", preview.status()["last_error"])

    def test_old_file_is_stale_and_missing_file_is_reported(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "oak-preview.jpg"
            path.write_bytes(JPEG)
            old = time.time() - 10
            import os
            os.utime(path, (old, old))
            preview = SharedJpegPreview(path, "OAK-D Pro W")
            self.assertIsNone(preview.jpeg())
            self.assertFalse(preview.status()["valid"])
            self.assertTrue(preview.status()["stale"])

            path.unlink()
            self.assertIsNone(preview.jpeg())
            self.assertGreater(preview.status()["read_failures"], 0)


if __name__ == "__main__":
    unittest.main()
