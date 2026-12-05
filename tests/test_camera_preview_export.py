"""Full-frame export from the ZED preview to the perception frame file."""

from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from camera_preview import CameraPreview, export_encoding, export_rate
from roboat.perception.frames import encoding, read_frame


PREVIEW_JPEG = b"\xff\xd8preview\xff\xd9"
EXPORT_JPEG = b"\xff\xd8full-side-by-side\xff\xd9"


class _Frame:
    count = 0

    def __init__(self, width, height):
        self.shape = (height, width, 3)
        _Frame.count += 1
        self.tag = _Frame.count % 251

    def __getitem__(self, key):
        # The preview crops the left eye; return a new frame so the export's frame stays whole.
        return _Frame(key[1].stop, self.shape[0])

    def __buffer__(self, _flags):
        # Raw export: rows of BGR bytes, filled with a per-frame value so a test can tell frames apart.
        height, width, _ = self.shape
        return memoryview(bytes([self.tag]) * (width * height * 3))


class _Camera:
    def __init__(self, done):
        self.done = done
        self.fps = self.width = self.height = None

    def open(self, *_args):
        return True

    def set(self, property_id, value):
        if property_id == _CV.CAP_PROP_FPS:
            self.fps = value
        elif property_id == _CV.CAP_PROP_FRAME_WIDTH:
            self.width = value
        elif property_id == _CV.CAP_PROP_FRAME_HEIGHT:
            self.height = value
        return True

    def get(self, _property_id):
        return self.fps

    def read(self):
        time.sleep(1 / self.fps)
        if self.done.is_set():
            return False, None
        return True, _Frame(self.width, self.height)

    def release(self):
        pass


class _Encoded:
    def __init__(self, payload):
        self.payload = payload

    def tobytes(self):
        return self.payload

    def __buffer__(self, _flags):
        return memoryview(self.payload)


class _CV:
    CAP_V4L2 = 1
    CAP_PROP_FRAME_WIDTH = 2
    CAP_PROP_FRAME_HEIGHT = 3
    CAP_PROP_FPS = 4
    IMWRITE_JPEG_QUALITY = 5

    def __init__(self, done, *, export_gate=None, fail_export_encode=False):
        self.done = done
        self.export_gate = export_gate
        self.fail_export_encode = fail_export_encode
        self.exports = []
        self.previews = 0

    def VideoCapture(self):
        return _Camera(self.done)

    def imencode(self, _extension, frame, options):
        if options[1] == 70:
            self.previews += 1
            return True, _Encoded(PREVIEW_JPEG)
        self.exports.append((frame.shape, options[1]))
        if self.export_gate is not None:
            self.export_gate.wait(5)
        if self.fail_export_encode:
            return False, None
        return True, _Encoded(EXPORT_JPEG)


class CameraPreviewExportTest(unittest.TestCase):
    def setUp(self):
        self.directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.device = self.directory / "video0"
        self.device.touch()
        self.done = threading.Event()
        self.enterContext(patch("camera_preview._CAPTURE_CHECK_SECONDS", 0.15))
        self.enterContext(patch("camera_preview.usb_link_speed", return_value=5000))

    def start(self, cv, **options):
        preview = CameraPreview(cv, self.device, self.done, name="ZED front", **options)

        def stop():
            self.done.set()
            preview._thread.join(timeout=2)

        self.addCleanup(stop)
        return preview

    def wait_for(self, predicate, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.01)
        self.fail("condition was not reached before timeout")

    def test_exports_the_full_side_by_side_frame_at_the_export_rate(self):
        cv = _CV(self.done)
        path = self.directory / "zed_front.rbf"
        preview = self.start(cv, frame_export=path, camera_id="zed_front", export_fps=5, export_encoding="jpeg")
        self.wait_for(lambda: preview.status()["exported_frames"] >= 3)
        started = time.time()
        header, jpeg = read_frame(path)
        self.assertEqual(jpeg, EXPORT_JPEG)
        self.assertEqual(header["camera"], "zed_front")
        self.assertEqual((header["width"], header["height"], header["layout"]), (2560, 720, "side_by_side"))
        self.assertEqual(header["mode"], "HD720 2560x720@60")
        self.assertEqual(header["source"], str(self.device))
        self.assertEqual(encoding(header), "jpeg")
        self.assertGreaterEqual(header["sequence"], 3)
        self.assertLessEqual(abs(started - header["capture_seconds"]), 2)
        self.assertTrue(all(shape == (720, 2560, 3) and quality == 90 for shape, quality in cv.exports))
        # The 60 fps stream is exported at no more than 5 fps while the preview keeps its own rate.
        before, exported = time.monotonic(), preview.status()["exported_frames"]
        time.sleep(0.6)
        self.assertLessEqual(preview.status()["exported_frames"] - exported, 5 * (time.monotonic() - before) + 1)
        status = preview.status()
        self.assertTrue(status["valid"])
        self.assertEqual(preview.jpeg(), PREVIEW_JPEG)
        self.assertGreater(status["preview_fps"], 5)
        self.assertEqual((status["export_failures"], status["encode_failures"]), (0, 0))

    def test_a_busy_export_is_skipped_without_holding_up_the_preview(self):
        gate = threading.Event()
        self.addCleanup(gate.set)
        cv = _CV(self.done, export_gate=gate)
        preview = self.start(cv, frame_export=self.directory / "zed_rear.rbf", camera_id="zed_rear",
                             export_encoding="jpeg")
        self.wait_for(lambda: len(cv.exports) == 1)
        sequence = preview.status()["sequence"]
        self.wait_for(lambda: preview.status()["export_skipped"] >= 3 and preview.status()["sequence"] > sequence + 3)
        self.assertEqual(len(cv.exports), 1)
        self.assertTrue(preview.status()["valid"])
        gate.set()
        self.wait_for(lambda: preview.status()["exported_frames"] >= 2)
        self.assertEqual(read_frame(self.directory / "zed_rear.rbf")[0]["camera"], "zed_rear")

    def test_export_failures_are_counted_and_never_touch_the_preview(self):
        for name, cv, path in (
            ("missing directory", _CV(self.done), self.directory / "missing" / "zed_front.rbf"),
            ("encoder", _CV(self.done, fail_export_encode=True), self.directory / "zed_front.rbf"),
        ):
            with self.subTest(failure=name):
                with self.assertLogs("camera_preview", "WARNING") as logs:
                    preview = CameraPreview(cv, self.device, self.done, frame_export=path, export_fps=10,
                                            export_encoding="jpeg")
                    try:
                        self.wait_for(lambda: preview.status()["export_failures"] >= 3)
                        status = preview.status()
                    finally:
                        self.done.set()
                        preview._thread.join(timeout=2)
                        self.done.clear()
                self.assertEqual(len(logs.records), 1, "a repeated failure is logged once")
                self.assertTrue(status["valid"])
                self.assertIsNone(status["last_error"])
                self.assertEqual((status["exported_frames"], status["encode_failures"]), (0, 0))
                self.assertFalse(path.exists())

    def test_without_an_export_path_nothing_is_written_and_status_is_unchanged(self):
        cv = _CV(self.done)
        preview = self.start(cv)
        self.wait_for(lambda: preview.status()["valid"] and cv.previews >= 3)
        status = preview.status()
        for key in ("exported_frames", "export_skipped", "export_failures"):
            self.assertNotIn(key, status)
        self.assertEqual(cv.exports, [])
        self.assertEqual(sorted(path.name for path in self.directory.iterdir()), ["video0"])

    def test_default_export_writes_every_captured_frame_raw(self):
        cv = _CV(self.done)
        path = self.directory / "zed_front.rbf"
        preview = self.start(cv, frame_export=path, camera_id="zed_front")
        self.wait_for(lambda: preview.status()["exported_frames"] >= 20)
        status = preview.status()
        self.assertEqual(preview.jpeg(), PREVIEW_JPEG)
        # Stop capture first so reading the file never races the next replace.
        self.done.set()
        preview._thread.join(timeout=2)
        header, payload = read_frame(path)
        self.assertEqual((encoding(header), header["width"], header["height"]), ("bgr24", 2560, 720))
        self.assertEqual(len(payload), 2560 * 720 * 3)
        self.assertEqual(len(set(bytes(payload[:: 4096]))), 1)
        self.assertEqual(cv.exports, [], "raw export never encodes")
        # No rate cap: about as many frames are exported as are captured (60 fps here) once the stream is up.
        self.assertGreaterEqual(status["exported_frames"] + status["export_skipped"], 20)
        self.assertEqual(status["export_failures"], 0)

    def test_sequence_counts_the_frames_written(self):
        cv = _CV(self.done)
        path = self.directory / "zed_front.rbf"
        preview = self.start(cv, frame_export=path)
        self.wait_for(lambda: preview.status()["exported_frames"] >= 2)
        self.done.set()
        preview._thread.join(timeout=2)
        first = read_frame(path)[0]["sequence"]
        self.assertEqual(first, preview.status()["exported_frames"])

    def test_camera_id_defaults_to_the_file_name(self):
        cv = _CV(self.done)
        preview = self.start(cv, frame_export=self.directory / "zed_front.rbf")
        self.wait_for(lambda: preview.status()["exported_frames"] >= 1)
        self.assertEqual(read_frame(self.directory / "zed_front.rbf")[0]["camera"], "zed_front")


class ExportRateTest(unittest.TestCase):
    def test_export_rate_is_every_frame_or_a_1_to_120_fps_cap(self):
        self.assertEqual(export_rate("0"), 0.0)
        self.assertEqual(export_rate("10"), 10.0)
        self.assertEqual(export_rate(1), 1.0)
        self.assertEqual(export_rate(120), 120.0)
        for value in ("0.5", "121", "nan", "inf", "-1"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                export_rate(value)

    def test_export_encoding(self):
        self.assertEqual(export_encoding("raw"), "raw")
        self.assertEqual(export_encoding("jpeg"), "jpeg")
        with self.assertRaises(ValueError):
            export_encoding("png")


if __name__ == "__main__":
    unittest.main()
