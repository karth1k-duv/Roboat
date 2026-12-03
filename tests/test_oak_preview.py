"""Offline tests for the OAK PoE JPEG provider with injected fakes."""

from pathlib import Path
import sys
import tempfile
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from camera_preview import SharedJpegPreview
from roboat.sensors import oak_preview
from roboat.sensors.oak_preview import (
    OakDeviceMismatch, OakJpegPublisher, OakUnavailable, parse_camera_ip, write_jpeg_atomic,
)


JPEG = b"\xff\xd8frame\xff\xd9"
CAMERA_IP = "192.168.1.44"


class FakeClock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


class FakeQueue:
    """Return scripted frames; None means an empty nonblocking poll."""

    def __init__(self, script, clock, shutdown, step=0.05):
        self.script = list(script)
        self.clock = clock
        self.shutdown = shutdown
        self.step = step
        self.polls = 0

    def tryGet(self):
        self.polls += 1
        self.clock.now += self.step
        if not self.script:
            self.shutdown.set()
            return None
        item = self.script.pop(0)
        if isinstance(item, Exception):
            raise item
        return item


class FakeFrame:
    def __init__(self, image="image"):
        self.image = image

    def getCvFrame(self):
        if isinstance(self.image, Exception):
            raise self.image
        return self.image


class FakeEncoded:
    def __init__(self, payload):
        self.payload = payload

    def tobytes(self):
        return self.payload


class FakeCv:
    IMWRITE_JPEG_QUALITY = 1
    ROTATE_180 = 180

    def rotate(self, image, code):
        return ("rotated", code, image)

    def __init__(self, payload=JPEG):
        self.payload = payload
        self.calls = []

    def imencode(self, extension, image, params):
        self.calls.append((extension, image, params))
        return True, FakeEncoded(self.payload)


class FakeDai:
    """Minimal DepthAI v3 surface used by the provider, recording every call."""

    def __init__(self, queue_factory, device_name=CAMERA_IP, device_id="ID-A",
                 open_error=None, running=True):
        self.calls = []
        self.queue_factory = queue_factory
        self.queue = None
        self.running = running
        self.closed = False
        self.stopped = False
        fake = self

        class DeviceInfo:
            def __init__(self, address):
                fake.calls.append(("DeviceInfo", address))
                self.name = address

        class Device:
            def __init__(self, info):
                fake.calls.append(("Device", info.name))
                if open_error is not None:
                    raise open_error

            def getDeviceInfo(self):
                return SimpleNamespace(name=device_name)

            def getDeviceId(self):
                return device_id

            def close(self):
                fake.closed = True

        class Output:
            def createOutputQueue(self, maxSize, blocking):
                fake.calls.append(("createOutputQueue", maxSize, blocking))
                fake.queue = fake.queue_factory()
                return fake.queue

        class CameraNode:
            def build(self, socket):
                fake.calls.append(("build", socket))
                return self

            def requestOutput(self, size, type, fps):
                fake.calls.append(("requestOutput", size, type, fps))
                return Output()

        class Pipeline:
            def __init__(self, device):
                fake.calls.append(("Pipeline", type(device).__name__))

            def create(self, node):
                fake.calls.append(("create", node))
                return CameraNode()

            def start(self):
                fake.calls.append(("start",))

            def isRunning(self):
                return fake.running

            def stop(self):
                fake.stopped = True

        self.DeviceInfo = DeviceInfo
        self.Device = Device
        self.Pipeline = Pipeline
        self.node = SimpleNamespace(Camera="CameraNode")
        self.CameraBoardSocket = SimpleNamespace(CAM_A="CAM_A")
        self.ImgFrame = SimpleNamespace(Type=SimpleNamespace(BGR888p="BGR888p"))


def make_publisher(directory, script, fps=5.0, cv=None, *, step=0.05, rotate_180=False, **dai_options):
    clock = FakeClock()
    shutdown = Event()
    dai = FakeDai(lambda: FakeQueue(script, clock, shutdown, step), **dai_options)
    publisher = OakJpegPublisher(CAMERA_IP, Path(directory) / "oak-preview.jpg", fps=fps,
                                 dai=dai, cv=cv or FakeCv(), monotonic=clock, rotate_180=rotate_180)
    return publisher, dai, shutdown, clock


class AddressTest(unittest.TestCase):
    def test_requires_explicit_unicast_ipv4(self):
        self.assertEqual(parse_camera_ip(" 192.168.1.44 "), "192.168.1.44")
        self.assertEqual(parse_camera_ip("169.254.1.222"), "169.254.1.222")
        for bad in (None, "", "auto", "0.0.0.0", "127.0.0.1", "224.0.0.1",
                    "255.255.255.255", "192.168.1", "fe80::1", "camera.local"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                parse_camera_ip(bad)

    def test_rejects_out_of_range_settings(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "oak.jpg"
            for options in ({"fps": 0}, {"fps": 30}, {"size": (4000, 3000)}, {"quality": 0}):
                with self.subTest(options=options), self.assertRaises(ValueError):
                    OakJpegPublisher(CAMERA_IP, path, dai=object(), cv=object(), **options)


class AtomicWriteTest(unittest.TestCase):
    def test_replaces_file_and_leaves_no_temporary_files(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "oak-preview.jpg"
            path.write_bytes(b"\xff\xd8old\xff\xd9")
            write_jpeg_atomic(path, JPEG)
            self.assertEqual(path.read_bytes(), JPEG)
            self.assertEqual(list(Path(directory).iterdir()), [path])
            self.assertEqual(SharedJpegPreview(path, "OAK-D Pro W").jpeg(), JPEG)

    def test_rejects_incomplete_or_oversized_payloads_without_touching_target(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "oak-preview.jpg"
            path.write_bytes(JPEG)
            with self.assertRaises(ValueError):
                write_jpeg_atomic(path, b"\xff\xd8partial")
            with self.assertRaises(ValueError):
                write_jpeg_atomic(path, b"\xff\xd8" + b"x" * 64 + b"\xff\xd9", max_bytes=16)
            self.assertEqual(path.read_bytes(), JPEG)
            self.assertEqual(list(Path(directory).iterdir()), [path])

    def test_failed_replace_removes_temporary_file(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "oak-preview.jpg"
            with patch.object(oak_preview.os, "replace", side_effect=OSError("locked")):
                with self.assertRaises(OSError):
                    write_jpeg_atomic(path, JPEG)
            self.assertEqual(list(Path(directory).iterdir()), [])


class PublisherTest(unittest.TestCase):
    def test_opens_only_requested_ip_and_one_bounded_cam_a_stream(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, dai, shutdown, _ = make_publisher(directory, [FakeFrame()])
            self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual(dai.calls, [
                ("DeviceInfo", CAMERA_IP), ("Device", CAMERA_IP), ("Pipeline", "Device"),
                ("create", "CameraNode"), ("build", "CAM_A"),
                ("requestOutput", (640, 400), "BGR888p", 5.0),
                ("createOutputQueue", 1, False), ("start",),
            ])
            self.assertEqual((Path(directory) / "oak-preview.jpg").read_bytes(), JPEG)
            self.assertEqual(publisher.status["published"], 1)
            self.assertEqual(publisher.status["device_id"], "ID-A")
            self.assertEqual(publisher.status["state"], "stopped")
            self.assertTrue(dai.stopped and dai.closed)

    def test_rotate_180_turns_each_frame_before_encoding(self):
        for rotate, expected in ((False, "image"), (True, ("rotated", 180, "image"))):
            with self.subTest(rotate=rotate), tempfile.TemporaryDirectory() as directory:
                cv = FakeCv()
                publisher, _, shutdown, _ = make_publisher(directory, [FakeFrame()], cv=cv, rotate_180=rotate)
                publisher.run_once(shutdown)
                self.assertEqual(cv.calls[0][1], expected)

    def test_caps_publish_rate_with_nonblocking_polls(self):
        with tempfile.TemporaryDirectory() as directory:
            # Frames every 0.05 s with gaps; 2 FPS should publish every 0.5 s.
            script = [FakeFrame() if index % 2 == 0 else None for index in range(40)]
            publisher, dai, shutdown, _ = make_publisher(directory, script, fps=2.0)
            publisher.run_once(shutdown)
            self.assertEqual(publisher.status["published"], 4)
            self.assertEqual(publisher.status["throttled"], 16)
            self.assertGreater(dai.queue.polls, 40)

    def test_preview_keeps_frames_that_arrive_slightly_early(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, _, shutdown, _ = make_publisher(
                directory, [FakeFrame() for _ in range(5)], step=0.195)
            self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual(publisher.status["published"], 5)

    def test_bad_frames_count_failures_and_keep_last_good_file(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "oak-preview.jpg"
            path.write_bytes(JPEG)
            publisher, _, shutdown, _ = make_publisher(
                directory, [FakeFrame(RuntimeError("bad frame"))], cv=FakeCv(b"not jpeg"))
            publisher.run_once(shutdown)
            self.assertEqual(publisher.status["encode_failures"], 1)
            self.assertEqual(path.read_bytes(), JPEG)

            publisher, _, shutdown, _ = make_publisher(
                directory, [FakeFrame()], cv=FakeCv(b"not jpeg"))
            publisher.run_once(shutdown)
            self.assertEqual(publisher.status["encode_failures"], 1)
            self.assertIn("invalid JPEG", publisher.status["last_error"])
            self.assertEqual(path.read_bytes(), JPEG)

    def test_open_failure_is_reported_and_retried_by_run(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, dai, shutdown, _ = make_publisher(
                directory, [], open_error=RuntimeError("X_LINK_DEVICE_NOT_FOUND"))
            self.assertFalse(publisher.run_once(shutdown))
            self.assertEqual(publisher.status["state"], "open_failed")
            self.assertIn("X_LINK", publisher.status["last_error"])

            attempts = []
            original = publisher.run_once

            def counted(done):
                attempts.append(1)
                if len(attempts) == 3:
                    done.set()
                return original(done)

            publisher.run_once = counted
            publisher.run(Event(), retry_seconds=0)
            self.assertEqual(len(attempts), 3)
            self.assertEqual(publisher.status["open_failures"], 4)

    def test_wrong_device_is_refused_and_not_retried(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, dai, shutdown, _ = make_publisher(directory, [], device_name="192.168.1.45")
            with self.assertRaises(OakDeviceMismatch):
                publisher.run(shutdown)
            self.assertEqual(publisher.status["state"], "wrong_device")
            self.assertTrue(dai.closed)
            self.assertNotIn(("start",), dai.calls)

            publisher, dai, shutdown, _ = make_publisher(directory, [], device_id="ID-B")
            publisher.expected_device_id = "ID-A"
            with self.assertRaises(OakDeviceMismatch):
                publisher.run_once(shutdown)
            self.assertFalse((Path(directory) / "oak-preview.jpg").exists())

    def test_stall_and_pipeline_loss_close_the_device(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, dai, shutdown, _ = make_publisher(directory, [None] * 200)
            self.assertFalse(publisher.run_once(shutdown))
            self.assertEqual(publisher.status["state"], "stalled")
            self.assertEqual(publisher.status["stalls"], 1)
            self.assertTrue(dai.closed)

            publisher, dai, shutdown, _ = make_publisher(directory, [FakeFrame()], running=False)
            self.assertFalse(publisher.run_once(shutdown))
            self.assertEqual(publisher.status["state"], "disconnected")
            self.assertTrue(dai.stopped and dai.closed)

            publisher, dai, shutdown, _ = make_publisher(directory, [RuntimeError("link lost")])
            self.assertFalse(publisher.run_once(shutdown))
            self.assertEqual(publisher.status["state"], "stream_failed")
            self.assertTrue(dai.closed)


class DependencyTest(unittest.TestCase):
    def test_missing_depthai_is_reported_without_hardware(self):
        with patch.dict(sys.modules, {"depthai": None}):
            with self.assertRaises(OakUnavailable):
                oak_preview._load_depthai()

    def test_depthai_v2_is_rejected(self):
        with patch.dict(sys.modules, {"depthai": SimpleNamespace(node=SimpleNamespace())}):
            with self.assertRaisesRegex(OakUnavailable, "v3"):
                oak_preview._load_depthai()

    def test_cli_exits_cleanly_when_dependency_or_address_is_missing(self):
        with tempfile.TemporaryDirectory() as directory:
            output = str(Path(directory) / "oak.jpg")
            with patch.dict(sys.modules, {"depthai": None}), patch("sys.stderr"):
                self.assertEqual(oak_preview.main(["--ip", CAMERA_IP, "--output", output]), 2)
                self.assertEqual(oak_preview.main(["--ip", "auto", "--output", output]), 2)
                self.assertEqual(oak_preview.main(
                    ["--ip", CAMERA_IP, "--output", str(Path(directory) / "missing" / "x.jpg")]), 2)
            with patch("sys.stderr"), self.assertRaises(SystemExit):
                oak_preview.main(["--output", output])


if __name__ == "__main__":
    unittest.main()
