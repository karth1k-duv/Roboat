from contextlib import closing
from http.client import HTTPConnection
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from camera_preview import CameraPreview, DEFAULT_PREVIEW_FPS, SharedJpegPreview, _left_eye, usb_link_speed, zed_modes
from roboat.core.sensor_settings import SensorSettingsStore, defaults
from roboat.sensors.oak_preview import DEFAULT_FPS as OAK_RGB_FPS
from server import Control, OAK_DEPTH_JPEG, OAK_DEPTH_JSON, PilotServer, SENSOR_SETTINGS_ROUTE


JPEG = b"\xff\xd8mock-jpeg\xff\xd9"
NEW_JPEG = b"\xff\xd8mock-new-jpeg\xff\xd9"


class _Frame:
    def __init__(self, width, height):
        self.shape = (height, width, 3)
        self.crop = None

    def __getitem__(self, key):
        self.crop = key
        return self


class _Camera:
    def __init__(self, done, *, fail_read=False, fast_failure=None):
        self.done = done
        self.fail_read = fail_read
        self.open_count = 0
        self.release_count = 0
        self.requested_fps = None
        self.width = self.height = None
        self.fast_failure = fast_failure

    def open(self, *_args):
        self.open_count += 1
        return self.fast_failure != "open"

    def set(self, property_id, value):
        if property_id == _CV.CAP_PROP_FPS:
            self.requested_fps = value
        elif property_id == _CV.CAP_PROP_FRAME_WIDTH:
            self.width = value
        elif property_id == _CV.CAP_PROP_FRAME_HEIGHT:
            self.height = value
        return True

    def get(self, property_id):
        assert property_id == _CV.CAP_PROP_FPS
        return 15 if self.fast_failure == "readback" else self.requested_fps

    def read(self):
        slow = self.fast_failure == "slow" or self.requested_fps == 15
        rate = 60 if self.fast_failure == "over-cap" else 15 if slow else self.requested_fps
        time.sleep(1 / rate)
        if self.done.is_set() or self.fail_read or self.fast_failure == "read":
            return False, None
        width = self.width - 1 if self.fast_failure == "size" else self.width
        return True, _Frame(width, self.height)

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
        self.encode_count += 1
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
        with tempfile.TemporaryDirectory() as directory, patch("camera_preview._CAPTURE_CHECK_SECONDS", 0.15), \
                patch("camera_preview.usb_link_speed", return_value=5000):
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
                self.assertGreater(status["capture_fps"], 50)
                self.assertLessEqual(status["preview_fps"], 30)
                self.assertEqual(status["capture_profile"], "HD720 2560x720@60")
                self.assertEqual(status["usb_speed_mbps"], 5000)
                self.assertIsNone(status["dropped_frames"])
                self.assertFalse(status["dropped_frames_measurable"])
                self.assertEqual(len(cv.cameras), 1)
                self.assertEqual(cv.cameras[0].open_count, 1)
                self.assertEqual(cv.cameras[0].requested_fps, 60)
            finally:
                done.set()
                preview._thread.join(timeout=1)

    def test_falls_back_to_15_when_30_cannot_open_negotiate_or_deliver(self):
        for failure in ("open", "readback", "read", "slow", "size"):
            with self.subTest(failure=failure), tempfile.TemporaryDirectory() as directory:
                device = Path(directory) / "video0"
                device.touch()
                done = threading.Event()
                cv = _CV(done, fast_failure=failure)
                with patch("camera_preview._CAPTURE_CHECK_SECONDS", 0.15), \
                        patch("camera_preview.usb_link_speed", return_value=480):
                    preview = CameraPreview(cv, device, done)
                    try:
                        self.wait_for(lambda: len(cv.cameras) == 2 and preview.status()["valid"])
                        self.assertEqual(cv.cameras[0].release_count, 1)
                        self.assertEqual(cv.cameras[0].requested_fps, None if failure == "open" else 30)
                        self.assertEqual(cv.cameras[1].requested_fps, 15)
                        self.assertEqual(preview.status()["capture_profile"], "VGA 1344x376@15")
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
        with tempfile.TemporaryDirectory() as directory, patch("camera_preview._CAPTURE_CHECK_SECONDS", 0.15):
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

    def test_profile_order_usb_speed_and_operator_limits(self):
        def rates(profile, cap, speed):
            return [(mode.family, mode.fps) for mode in zed_modes(profile, cap, speed)]

        self.assertEqual(rates("auto", None, 5000), [
            ("hd720", 60), ("hd720", 30), ("vga", 100), ("vga", 60), ("vga", 30), ("vga", 15),
        ])
        self.assertEqual(rates("auto", None, 480), [("vga", 30), ("vga", 15)])
        self.assertEqual(rates("auto", 40, None), [("hd720", 30), ("vga", 30), ("vga", 15)])
        self.assertEqual(rates("vga", 70, 5000), [("vga", 60), ("vga", 30), ("vga", 15)])
        self.assertEqual(rates("hd720", None, 480), [])
        self.assertEqual(rates("VGA@60", None, 5000), [("vga", 60), ("vga", 30), ("vga", 15)])
        self.assertEqual(rates("HD720@30", None, 480), [("vga", 30), ("vga", 15)])

    def test_save_reprofiles_only_the_changed_camera_off_the_http_thread(self):
        with tempfile.TemporaryDirectory() as directory, patch("camera_preview._CAPTURE_CHECK_SECONDS", 0.16), \
                patch("camera_preview.usb_link_speed", return_value=480):
            root = Path(directory)
            done = threading.Event()
            release_allowed = threading.Event()
            self.addCleanup(release_allowed.set)
            providers = [_CV(done), _CV(done)]
            previews = {}
            for index, cv in enumerate(providers, 1):
                device = root / f"video{index}"
                device.touch()
                previews[f"/api/camera/{index}.jpg"] = CameraPreview(cv, device, done)
            control = Control(100, simulated=True, pilot_password="test-key", simulation_only=True)
            store = SensorSettingsStore(root / "sensor-settings.json")
            with PilotServer(("127.0.0.1", 0), control, previews, sensor_settings=store) as server:
                worker = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True)
                worker.start()
                first, second = previews.values()
                try:
                    self.wait_for(lambda: all(preview.status()["valid"] for preview in previews.values()))
                    second_before = second.status()["sequence"]
                    release = providers[0].cameras[0].release

                    def delayed_release():
                        release_allowed.wait(3)
                        release()

                    settings = defaults()
                    settings["zed1"] = {"profile": "VGA@15", "preview_fps": 7}
                    headers = {"Origin": f"http://127.0.0.1:{server.server_port}",
                               "X-Pilot-Password": "test-key", "Content-Type": "application/json"}
                    with patch.object(providers[0].cameras[0], "release", delayed_release):
                        with closing(HTTPConnection("127.0.0.1", server.server_port, timeout=2)) as client:
                            client.request("PUT", SENSOR_SETTINGS_ROUTE, headers=headers,
                                           body=json.dumps({"version": 0, "settings": settings}))
                            with client.getresponse() as response:
                                self.assertEqual(response.status, 200)
                                self.assertEqual(json.load(response)["applied"]["zed2"]["capture_profile"],
                                                 "VGA 1344x376@30")
                        self.assertEqual(len(providers[0].cameras), 1)
                        release_allowed.set()
                        self.wait_for(lambda: first.status()["valid"] and first.status()["preview_limit_fps"] == 7)
                    self.assertEqual(first.status()["capture_profile"], "VGA 1344x376@15")
                    self.assertIsNone(first.status()["fallback_reason"])
                    self.assertGreater(second.status()["sequence"], second_before)
                    self.assertEqual(len(providers[1].cameras), 1)
                    self.assertEqual(providers[1].cameras[0].release_count, 0)
                    self.assertEqual(providers[0].cameras[0].release_count, 1)
                finally:
                    release_allowed.set()
                    done.set()
                    server.shutdown()
                    worker.join(2)
                    for preview in previews.values():
                        preview._thread.join(1)

    def test_explicit_settings_profile_keeps_cli_capture_ceiling(self):
        with tempfile.TemporaryDirectory() as directory, patch("camera_preview._CAPTURE_CHECK_SECONDS", 0.15), \
                patch("camera_preview.usb_link_speed", return_value=5000):
            device = Path(directory) / "video0"
            device.touch()
            done = threading.Event()
            cv = _CV(done)
            preview = CameraPreview(cv, device, done, capture_fps=15)
            try:
                self.wait_for(lambda: preview.status()["valid"])
                preview.configure({"profile": "VGA@100", "preview_fps": 10})
                self.wait_for(lambda: preview.status()["valid"] and preview.status()["preview_limit_fps"] == 10)
                self.assertEqual(preview.status()["capture_profile"], "VGA 1344x376@15")
                self.assertIn("capture rate limit", preview.status()["fallback_reason"])
                self.assertEqual([camera.requested_fps for camera in cv.cameras], [15, 15])
            finally:
                done.set()
                preview._thread.join(1)

    def test_camera_falls_back_when_delivery_exceeds_cli_capture_ceiling(self):
        with tempfile.TemporaryDirectory() as directory, patch("camera_preview._CAPTURE_CHECK_SECONDS", 0.15), \
                patch("camera_preview.usb_link_speed", return_value=480):
            device = Path(directory) / "video0"
            device.touch()
            done = threading.Event()
            cv = _CV(done, fast_failure="over-cap")
            preview = CameraPreview(cv, device, done, capture_fps=30,
                                    settings={"profile": "VGA@30", "preview_fps": "max"})
            try:
                self.wait_for(lambda: preview.status()["valid"])
                self.assertEqual([camera.requested_fps for camera in cv.cameras], [30, 15])
                self.assertEqual(preview.status()["capture_profile"], "VGA 1344x376@15")
                self.assertIn("delivered", preview.status()["fallback_reason"])
            finally:
                done.set()
                preview._thread.join(1)

    def test_reads_nearest_usb_speed_from_sysfs(self):
        with tempfile.TemporaryDirectory() as directory:
            sysfs = Path(directory)
            device = sysfs / "video0" / "device"
            device.mkdir(parents=True)
            (sysfs / "speed").write_text("5000", encoding="ascii")
            (device.parent / "speed").write_text("480\n", encoding="ascii")
            self.assertEqual(usb_link_speed(Path("/dev/video0"), sysfs), 480)
            self.assertIsNone(usb_link_speed(Path("/dev/video1"), sysfs))

    def test_left_eye_is_cropped_before_downscaling(self):
        frame = _Frame(3000, 900)
        with patch.object(_CV, "resize", create=True, return_value="scaled") as resize, \
                patch.object(_CV, "INTER_AREA", create=True, new=7):
            self.assertEqual(_left_eye(_CV, frame), "scaled")
            self.assertEqual(frame.crop, (slice(None), slice(1500)))
            resize.assert_called_once_with(frame, (1280, 768), interpolation=7)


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
        self.rgb_status = self.rgb.with_suffix(".json")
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
        self.pilot = self.enterContext(PilotServer(("127.0.0.1", 0), control, previews,
                                                  oak_depth_path=self.metadata, oak_color_status_path=self.rgb_status))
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
        self.assertEqual(self.get(depth["url"]), (200, JPEG))
        self.assertEqual(json.loads(self.get(OAK_DEPTH_JSON)[1]), self.summary)

    def test_camera_inventory_reads_fresh_capture_rates_from_sidecars(self):
        color_status = {"schema_version": 1, "updated_seconds": time.time(),
                        "capture_profile": "1280x800@60 MJPEG", "capture_fps": 59.8}
        self.rgb_status.write_text(json.dumps(color_status), encoding="utf-8")
        self.metadata.write_text(json.dumps({
            **self.summary, "capture_profile": "640x400@30", "capture_fps": 29.7,
            "fallback_reason": "60 fps did not hold",
        }), encoding="utf-8")
        code, body = self.get("/api/gcs/cameras")
        self.assertEqual(code, 200)
        rgb, depth = json.loads(body)["cameras"]
        self.assertEqual(rgb["capture_profile"], "1280x800@60 MJPEG")
        self.assertEqual(rgb["capture_fps"], 59.8)
        self.assertEqual(depth["capture_profile"], "640x400@30")
        self.assertEqual(depth["capture_fps"], 29.7)
        self.assertEqual(depth["fallback_reason"], "60 fps did not hold")

        self.rgb_status.write_text(json.dumps({**color_status, "updated_seconds": time.time() - 10}),
                                   encoding="utf-8")
        rgb = json.loads(self.get("/api/gcs/cameras")[1])["cameras"][0]
        self.assertTrue(rgb["valid"])
        self.assertIsNone(rgb["capture_fps"])
        self.assertNotIn("capture_profile", rgb)

    def test_legacy_jpegs_streams_and_depth_require_an_allowed_host(self):
        for route in (self.rgb_route, "/api/camera/1.jpg", "/api/camera/2.jpg",
                      "/api/camera/oak.mjpg?t=123", "/api/camera/oak-depth.mjpg", OAK_DEPTH_JPEG, OAK_DEPTH_JSON):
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
