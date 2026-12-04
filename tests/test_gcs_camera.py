from contextlib import closing
from http.client import HTTPConnection
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from camera_preview import CameraPreview, DEFAULT_PREVIEW_FPS, SharedJpegPreview
from roboat.sensors.oak_preview import DEFAULT_FPS as OAK_RGB_FPS
from server import Control, OAK_DEPTH_JPEG, OAK_DEPTH_JSON, PilotServer


JPEG = b"\xff\xd8mock-jpeg\xff\xd9"
NEW_JPEG = b"\xff\xd8mock-new-jpeg\xff\xd9"


class _Frame:
    shape = (2, 4, 3)

    def __getitem__(self, _key):
        return self


class _Camera:
    def __init__(self, done, *, fail_read=False, fast_failure=None):
        self.done = done
        self.fail_read = fail_read
        self.open_count = 0
        self.release_count = 0
        self.requested_fps = None
        self.fast_failure = fast_failure

    def open(self, *_args):
        self.open_count += 1
        return self.fast_failure != "open"

    def set(self, property_id, value):
        if property_id == _CV.CAP_PROP_FPS:
            self.requested_fps = value
        return True

    def get(self, property_id):
        assert property_id == _CV.CAP_PROP_FPS
        return 15 if self.fast_failure == "readback" else self.requested_fps

    def read(self):
        slow = self.fast_failure == "slow" or self.requested_fps == 15
        time.sleep(1 / 15 if slow else 0.01)
        if self.done.is_set() or self.fail_read or self.fast_failure == "read":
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

    def __init__(self, done, *, fail_read=False, fail_encode=False, fast_failure=None):
        self.done = done
        self.fail_read = fail_read
        self.fail_encode = fail_encode
        self.fast_failure = fast_failure
        self.cameras = []
        self.encode_count = 0

    def VideoCapture(self):
        camera = _Camera(self.done, fail_read=self.fail_read,
                         fast_failure=None if self.cameras else self.fast_failure)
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
                self.assertEqual(cv.cameras[0].requested_fps, 30)
            finally:
                done.set()
                preview._thread.join(timeout=1)

    def test_falls_back_to_15_when_30_cannot_open_negotiate_or_deliver(self):
        for failure in ("open", "readback", "read", "slow"):
            with self.subTest(failure=failure), tempfile.TemporaryDirectory() as directory:
                device = Path(directory) / "video0"
                device.touch()
                done = threading.Event()
                cv = _CV(done, fast_failure=failure)
                with patch("camera_preview._CAPTURE_CHECK_SECONDS", 0.15):
                    preview = CameraPreview(cv, device, done)
                    try:
                        self.wait_for(lambda: len(cv.cameras) == 2 and preview.status()["capture_fps"] is not None)
                        self.assertEqual(cv.cameras[0].release_count, 1)
                        self.assertEqual(cv.cameras[1].requested_fps, 15)
                        self.assertTrue(preview.status()["valid"])
                        self.assertLess(preview.status()["capture_fps"], 20)
                        self.assertEqual(preview.jpeg(), JPEG)
                    finally:
                        done.set()
                        preview._thread.join(timeout=1)

    def test_camera_read_failure_is_reported(self):
        with tempfile.TemporaryDirectory() as directory:
            device = Path(directory) / "video0"
            device.touch()
            done = threading.Event()
            preview = CameraPreview(_CV(done, fail_read=True), device, done, name="ZED 2", capture_fps=15)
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


class CameraRouteTest(unittest.TestCase):
    def setUp(self):
        directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.rgb = directory / "oak-preview.jpg"
        self.rgb.write_bytes(JPEG)
        self.depth = directory / "oak-depth.jpg"
        self.depth.write_bytes(JPEG)
        self.metadata = directory / "oak-depth.json"
        self.summary = {
            "schema_version": 1, "depth_units": "meters", "time_source": "host_receive",
            "capture_seconds": time.time(), "width": 320, "height": 200, "rotate_180": False,
            "valid_fraction": 0.7, "min_m": 0.5, "median_m": 1.0, "max_m": 2.0, "center_depth_m": 1.1,
        }
        self.metadata.write_text(json.dumps(self.summary), encoding="utf-8")
        control = Control(100, simulated=True, pilot_password="test-key", simulation_only=True)
        self.rgb_route = "/api/camera/oak.jpg"
        previews = {
            self.rgb_route: SharedJpegPreview(self.rgb, "OAK RGB"),
            OAK_DEPTH_JPEG: SharedJpegPreview(self.depth, "OAK depth"),
        }
        self.pilot = self.enterContext(PilotServer(("127.0.0.1", 0), control, previews, oak_depth_path=self.metadata))
        worker = threading.Thread(target=self.pilot.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True)
        worker.start()
        self.addCleanup(worker.join, 2)
        self.addCleanup(self.pilot.shutdown)

    def connection(self):
        return closing(HTTPConnection("127.0.0.1", self.pilot.server_port, timeout=2))

    def get(self, path, headers=None):
        with self.connection() as connection:
            connection.request("GET", path, headers=headers or {})
            with connection.getresponse() as response:
                return response.status, response.read()

    def test_rgb_and_depth_routes_work_without_a_recorder_gateway(self):
        self.assertEqual(DEFAULT_PREVIEW_FPS, 30)
        self.assertGreaterEqual(OAK_RGB_FPS, 15)
        code, response = self.get("/api/gcs/cameras")
        self.assertEqual(code, 200)
        self.assertEqual(self.get("/api/gcs/cameras", {"Host": "invalid.test"})[0], 403)
        rgb, depth = json.loads(response)["cameras"]
        self.assertEqual(rgb["timestamp_source"], "file_mtime")
        self.assertEqual(depth["timestamp_source"], "host_receive")
        self.assertGreaterEqual(depth["age_seconds"], 0)
        self.assertTrue(depth["valid"])
        self.assertEqual(depth["center_depth_m"], self.summary["center_depth_m"])
        self.assertEqual(self.get(rgb["url"]), (200, JPEG))
        self.assertEqual(self.get(rgb["url"], {"Host": "invalid.test"}), (200, JPEG))
        self.assertEqual(self.get(depth["url"]), (200, JPEG))
        self.assertEqual(json.loads(self.get(OAK_DEPTH_JSON)[1]), self.summary)

    def test_streams_and_depth_require_an_allowed_host(self):
        for route in ("/api/camera/oak.mjpg?t=123", "/api/camera/oak-depth.mjpg", OAK_DEPTH_JPEG, OAK_DEPTH_JSON):
            with self.subTest(route=route):
                with self.connection() as connection:
                    connection.request("GET", route, headers={"Host": "invalid.test"})
                    with connection.getresponse() as response:
                        self.assertEqual(response.status, 403)

    def test_mjpeg_sends_another_frame_on_the_same_connection(self):
        code, response = self.get("/api/gcs/cameras")
        self.assertEqual(code, 200)
        stream = json.loads(response)["cameras"][0]["stream_url"]
        with self.connection() as connection:
            connection.request("GET", stream + "?t=123")
            with connection.getresponse() as response:
                self.assertEqual(response.status, 200)
                self.assertEqual(response.getheader("Content-Type"), "multipart/x-mixed-replace; boundary=frame")
                for expected in (JPEG, NEW_JPEG):
                    self.assertEqual(response.readline(), b"--frame\r\n")
                    self.assertEqual(response.readline(), b"Content-Type: image/jpeg\r\n")
                    self.assertEqual(response.readline(), f"Content-Length: {len(expected)}\r\n".encode("ascii"))
                    self.assertEqual(response.readline(), b"\r\n")
                    self.assertEqual(response.read(len(expected)), expected)
                    self.assertEqual(response.readline(), b"\r\n")
                    if expected == JPEG:
                        self.rgb.write_bytes(NEW_JPEG)


if __name__ == "__main__":
    unittest.main()
