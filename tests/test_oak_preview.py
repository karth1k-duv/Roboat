"""Offline tests for the OAK PoE JPEG and IMU publisher with injected fakes."""

import json
import math
from datetime import timedelta
from pathlib import Path
from statistics import median
import sys
import tempfile
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from camera_preview import SharedJpegPreview
from roboat.core.sensor_settings import SensorSettingsStore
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

    def tryGetAll(self):
        item = self.tryGet()
        return [] if item is None else [item]


class FakeFrame:
    def __init__(self, data=JPEG):
        self.data = data

    def getData(self):
        if isinstance(self.data, Exception):
            raise self.data
        return self.data


class FakeEncoded:
    def __init__(self, payload):
        self.payload = payload

    def tobytes(self):
        return self.payload


class FakeCv:
    IMWRITE_JPEG_QUALITY = 1
    IMREAD_COLOR = 1
    ROTATE_180 = 180

    def rotate(self, image, code):
        return ("rotated", code, image)

    def imdecode(self, _payload, _mode):
        return "image"

    def __init__(self, payload=JPEG):
        self.payload = payload
        self.calls = []

    def imencode(self, extension, image, params):
        self.calls.append((extension, image, params))
        return True, FakeEncoded(self.payload)


class FakeDai:
    """Minimal DepthAI v3 surface used by the provider, recording every call."""

    def __init__(self, queue_factory, device_name=CAMERA_IP, device_id="ID-A",
                 open_error=None, running=True, imu_script=(), imu_error=None, start_errors=(),
                 depth_script=(), depth_errors=(), calibrated=False, rejected_imu_rates=(),
                 orientation_error=False, reject_calibrated=False):
        self.calls = []
        self.queue_factory = queue_factory
        self.queue = None
        self.running = running
        self.closed = False
        self.stopped = False
        self.close_count = 0
        self.stop_count = 0
        fake = self
        start_errors = iter(start_errors)
        depth_errors = iter(depth_errors)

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
                fake.close_count += 1

        class Output:
            def link(self, target):
                fake.calls.append(("link", target))

            def createOutputQueue(self, maxSize, blocking):
                fake.calls.append(("createOutputQueue", maxSize, blocking))
                fake.queue = fake.queue_factory()
                return fake.queue

        class CameraNode:
            def build(self, socket):
                fake.calls.append(("build", socket))
                return self

            def setImageOrientation(self, orientation):
                if orientation_error:
                    raise RuntimeError("orientation unsupported")
                fake.calls.append(("orientation", orientation))

            def requestOutput(self, size, type, fps):
                fake.calls.append(("requestOutput", size, type, fps))
                return Output()

        class Encoder:
            input = "encoder_input"
            bitstream = Output()

            def setDefaultProfilePreset(self, fps, profile):
                fake.calls.append(("preset", fps, profile))

            def setQuality(self, quality):
                fake.calls.append(("quality", quality))

        class ImuQueue:
            def __init__(self):
                self.script = iter(imu_script)

            def tryGetAll(self):
                item = next(self.script, [])
                if isinstance(item, Exception):
                    raise item
                return item

        class ImuNode:
            def __init__(self):
                self.out = SimpleNamespace(createOutputQueue=self.create_output_queue)

            def create_output_queue(self, maxSize, blocking):
                fake.calls.append(("imu_queue", maxSize, blocking))
                return ImuQueue()

            def enableIMUSensor(self, sensors, rate):
                fake.calls.append(("enableIMUSensor", sensors, rate))
                if rate in rejected_imu_rates:
                    raise RuntimeError(f"{rate} Hz rejected")
                if reject_calibrated and sensors.startswith("calibrated"):
                    raise RuntimeError("calibrated report unavailable")

            def setBatchReportThreshold(self, threshold):
                fake.calls.append(("setBatchReportThreshold", threshold))

            def setMaxBatchReports(self, maximum):
                fake.calls.append(("setMaxBatchReports", maximum))

        class DepthQueue:
            def __init__(self):
                self.script = iter(depth_script)

            def tryGetAll(self):
                item = next(self.script, None)
                if isinstance(item, Exception):
                    raise item
                return [] if item is None else [item]

        class StereoNode:
            left = "left"
            right = "right"

            def __init__(self):
                self.depth = SimpleNamespace(createOutputQueue=self.create_output_queue)

            def create_output_queue(self, maxSize, blocking):
                fake.calls.append(("depth_queue", maxSize, blocking))
                return DepthQueue()

        class Pipeline:
            def __init__(self, device):
                fake.calls.append(("Pipeline", type(device).__name__))

            def create(self, node):
                fake.calls.append(("create", node))
                if node == "ImuNode":
                    if imu_error is not None:
                        raise imu_error
                    return ImuNode()
                if node == "StereoNode":
                    error = next(depth_errors, None)
                    if error is not None:
                        raise error
                    return StereoNode()
                if node == "Encoder":
                    return Encoder()
                return CameraNode()

            def start(self):
                fake.calls.append(("start",))
                error = next(start_errors, None)
                if error is not None:
                    raise error

            def isRunning(self):
                return fake.running

            def stop(self):
                fake.stopped = True
                fake.stop_count += 1

        self.DeviceInfo = DeviceInfo
        self.Device = Device
        self.Pipeline = Pipeline
        self.node = SimpleNamespace(Camera="CameraNode", IMU="ImuNode", StereoDepth="StereoNode", VideoEncoder="Encoder")
        self.IMUSensor = SimpleNamespace(ACCELEROMETER_RAW="accelerometer", GYROSCOPE_RAW="gyroscope")
        if calibrated:
            self.IMUSensor.ACCELEROMETER = "calibrated accelerometer"
            self.IMUSensor.GYROSCOPE_CALIBRATED = "calibrated gyroscope"
        self.CameraBoardSocket = SimpleNamespace(CAM_A="CAM_A", CAM_B="CAM_B", CAM_C="CAM_C")
        self.CameraImageOrientation = SimpleNamespace(ROTATE_180_DEG="rotate 180")
        self.ImgFrame = SimpleNamespace(Type=SimpleNamespace(NV12="NV12", GRAY8="GRAY8"))
        self.VideoEncoderProperties = SimpleNamespace(Profile=SimpleNamespace(MJPEG="MJPEG"))


def make_publisher(directory, script, fps=5.0, cv=None, *, step=0.05, rotate_180=False,
                   imu_output=None, imu_rate=100, depth_output_dir=None, depth_fps=5, preview_fps=None,
                   size=(640, 400), sensor_settings=None, **dai_options):
    clock = FakeClock()
    shutdown = Event()
    dai = FakeDai(lambda: FakeQueue(script, clock, shutdown, step), **dai_options)
    publisher = OakJpegPublisher(CAMERA_IP, Path(directory) / "oak-preview.jpg", fps=fps, size=size,
                                 dai=dai, cv=cv or FakeCv(), monotonic=clock, rotate_180=rotate_180,
                                 imu_output=imu_output, imu_rate=imu_rate, wall_clock=lambda: 1234.5,
                                 depth_output_dir=depth_output_dir, depth_fps=depth_fps,
                                 preview_fps=fps if preview_fps is None else preview_fps,
                                 sensor_settings=sensor_settings)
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
            for options in ({"fps": 0}, {"fps": 61}, {"size": (4000, 3000)}, {"size": (300, 400)},
                            {"size": (640, 401)}, {"quality": 0}, {"preview_fps": 0}):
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
    def test_shared_file_rebuilds_the_pipeline_and_max_recovers_cli_defaults(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            store = SensorSettingsStore(root / "sensor-settings.json")
            store.save(store.load())
            publisher, dai, shutdown, clock = make_publisher(
                directory, [], fps=60, size=(1280, 800), preview_fps=30,
                depth_output_dir=root / "depth", depth_fps=60,
                imu_output=root / "oak-imu.json", imu_rate="max", sensor_settings=store.path,
            )
            selected = {"oak_color": {"profile": "640x400@30", "preview_fps": 8},
                        "oak_depth": {"fps": 5}, "oak_imu": {"rate": 400}}
            configs = []

            def queue_factory():
                configs.append((publisher.size, publisher.fps, publisher.preview_fps,
                                publisher.depth_fps, publisher.imu_rate))
                step = 1 / publisher.fps
                queue = FakeQueue([FakeFrame()] * (int(publisher.fps) + 3), clock, shutdown, step)
                index = len(configs)

                def save_change():
                    config = store.load()
                    if index == 1:
                        config["settings"].update(selected)
                    else:
                        for fields in config["settings"].values():
                            fields.update(dict.fromkeys(fields, "max"))
                    store.save(config)
                    return FakeFrame()

                if index < 3:
                    original = queue.tryGet

                    def read():
                        frame = original()
                        if queue.polls == 2:
                            save_change()
                        return frame

                    queue.tryGet = read
                return queue

            dai.queue_factory = queue_factory
            publisher.run(shutdown)
            self.assertEqual(configs, [
                ((1280, 800), 60, 30, 60, "max"),
                ((640, 400), 30, 8, 5, 400),
                ((1280, 800), 60, 30, 60, "max"),
            ])
            self.assertEqual(dai.stop_count, 3)
            self.assertEqual(dai.close_count, 3)
            self.assertEqual(publisher.status["imu_profile"][0], (500, 400))
            self.assertEqual(publisher.status["depth_profile"], "640x400@60")

    def test_opens_only_requested_ip_and_one_bounded_cam_a_stream(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, dai, shutdown, _ = make_publisher(directory, [FakeFrame()])
            self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual(dai.calls, [
                ("DeviceInfo", CAMERA_IP), ("Device", CAMERA_IP), ("Pipeline", "Device"),
                ("create", "CameraNode"), ("build", "CAM_A"),
                ("requestOutput", (640, 400), "NV12", 5.0),
                ("create", "Encoder"), ("preset", 5.0, "MJPEG"), ("quality", 70),
                ("link", "encoder_input"), ("createOutputQueue", 16, False), ("start",),
            ])
            self.assertEqual((Path(directory) / "oak-preview.jpg").read_bytes(), JPEG)
            self.assertEqual(publisher.status["published"], 1)
            self.assertEqual(publisher.status["device_id"], "ID-A")
            self.assertEqual(publisher.status["state"], "stopped")
            self.assertEqual(publisher.status["imu_state"], "off")
            self.assertTrue(dai.stopped and dai.closed)

    def test_rotate_180_uses_camera_orientation_with_no_host_encoding(self):
        with tempfile.TemporaryDirectory() as directory:
            cv = FakeCv()
            publisher, dai, shutdown, _ = make_publisher(directory, [FakeFrame()], cv=cv, rotate_180=True)
            self.assertTrue(publisher.run_once(shutdown))
            self.assertIn(("orientation", "rotate 180"), dai.calls)
            self.assertEqual(cv.calls, [])
            self.assertEqual(publisher.output_path.read_bytes(), JPEG)

    def test_host_rotation_only_decodes_published_previews(self):
        with tempfile.TemporaryDirectory() as directory:
            cv = FakeCv()
            publisher, _, shutdown, _ = make_publisher(
                directory, [FakeFrame()] * 6, fps=60, step=1 / 60, cv=cv, rotate_180=True, orientation_error=True,
            )
            numpy = SimpleNamespace(frombuffer=lambda payload, dtype: payload, uint8="uint8")
            with patch.dict(sys.modules, {"numpy": numpy}):
                self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual([call[1] for call in cv.calls], [("rotated", 180, "image")] * 3)

    def test_caps_publish_rate_with_nonblocking_polls(self):
        with tempfile.TemporaryDirectory() as directory:
            # Frames every 0.05 s with gaps; 2 FPS should publish every 0.5 s.
            script = [FakeFrame() if index % 2 == 0 else None for index in range(40)]
            publisher, dai, shutdown, _ = make_publisher(directory, script, fps=2.0)
            publisher.run_once(shutdown)
            self.assertEqual(publisher.status["published"], 4)
            self.assertEqual(publisher.status["throttled"], 16)
            self.assertGreater(dai.queue.polls, 40)

    def test_sixty_fps_capture_is_counted_with_preview_capped_at_thirty(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, _, shutdown, _ = make_publisher(
                directory, [FakeFrame() for _ in range(120)], fps=60, preview_fps=120, step=1 / 60,
                size=(1280, 800),
            )
            self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual(publisher.status["published"], 60)
            self.assertEqual(publisher.status["throttled"], 60)
            status = json.loads(publisher.color_status_path.read_bytes())
            self.assertEqual(status["capture_profile"], "1280x800@60 MJPEG")
            self.assertAlmostEqual(status["capture_fps"], 60, delta=0.5)

    def test_color_start_fallback_reduces_fps_then_resolution(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, dai, shutdown, _ = make_publisher(
                directory, [FakeFrame()], fps=60, size=(1280, 800),
                start_errors=[RuntimeError("60 fps failed"), RuntimeError("800p failed")],
            )
            self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual([call for call in dai.calls if call[0] == "requestOutput"], [
                ("requestOutput", (1280, 800), "NV12", 60),
                ("requestOutput", (1280, 800), "NV12", 30),
                ("requestOutput", (640, 400), "NV12", 30),
            ])
            status = json.loads(publisher.color_status_path.read_bytes())
            self.assertEqual(status["capture_profile"], "640x400@30 MJPEG")
            self.assertIn("60 fps failed", status["fallback_reason"])
            self.assertIn("800p failed", status["fallback_reason"])
            self.assertEqual(dai.close_count, 3)

    def test_depth_retries_slow_profiles_and_preserves_color(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, dai, shutdown, _ = make_publisher(
                directory, [FakeFrame()] * 60, fps=60, step=1 / 15, size=(1280, 800),
                depth_output_dir=Path(directory) / "depth", depth_fps=60,
                depth_script=[FakeFrame()] * 60,
            )
            with patch.object(publisher, "_write_depth"):
                self.assertTrue(publisher.run_once(shutdown))
            rates = [call[-1] for call in dai.calls if call[0] == "requestOutput" and call[2] == "GRAY8"]
            self.assertEqual(rates, [60, 60, 30, 30, 15, 15])
            self.assertEqual(publisher.status["capture_profile"], "1280x800@60 MJPEG")
            self.assertEqual(publisher.status["depth_profile"], "640x400@15")
            self.assertAlmostEqual(publisher.status["depth_capture_fps"], 15, delta=1)
            self.assertIn("received 15 fps", publisher.status["depth_fallback_reason"])

    def test_start_retries_preferred_color_when_lowering_depth(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, dai, shutdown, _ = make_publisher(
                directory, [FakeFrame()], fps=60, size=(1280, 800),
                depth_output_dir=Path(directory) / "depth", depth_fps=60,
                start_errors=[RuntimeError("combined pipeline failed")] * 3,
            )
            self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual(dai.close_count, 4)
            self.assertEqual(publisher.status["capture_profile"], "1280x800@60 MJPEG")
            self.assertIsNone(publisher.status["color_fallback_reason"])
            self.assertEqual(publisher.status["depth_profile"], "640x400@30")
            self.assertIn("combined pipeline failed", publisher.status["depth_fallback_reason"])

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
                directory, [FakeFrame(b"not jpeg")], cv=FakeCv(b"not jpeg"))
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
            self.assertEqual(publisher.status["open_failures"], 3)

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


def imu_message(*samples):
    def report(vector):
        return SimpleNamespace(x=vector[0], y=vector[1], z=vector[2])

    return SimpleNamespace(packets=[
        SimpleNamespace(acceleroMeter=report(accel), gyroscope=report(gyro)) for accel, gyro in samples
    ])


class ImuPublisherTest(unittest.TestCase):
    def test_enabled_imu_publishes_atomic_averages_in_the_chip_frame(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "oak-imu.json"
            path.write_text("old sample", encoding="utf-8")
            messages = [imu_message(
                ((0, 0, -9), (math.pi, 0, -math.pi / 2)),
                ((0, 0, -11), (0, 0, -math.pi)),
                ((math.nan, 0, 0), (math.inf, 0, 0)),
            )]
            publisher, dai, shutdown, _ = make_publisher(
                directory, [FakeFrame(), None, FakeFrame()], step=0.125, rotate_180=True,
                imu_output=path, imu_rate=200, imu_script=[messages],
            )
            self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual(dai.calls[-6:], [
                ("enableIMUSensor", "accelerometer", 200), ("enableIMUSensor", "gyroscope", 200),
                ("setBatchReportThreshold", 5), ("setMaxBatchReports", 20), ("imu_queue", 50, False), ("start",),
            ])
            data = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(data, {
                "schema_version": 1, "source": "OAK-D Pro W IMU", "device_id": "ID-A", "camera_ip": CAMERA_IP,
                "capture_seconds": 1234.5, "time_source": "host_receive", "window_seconds": 0.125,
                "sample_count": {"accelerometer": 2, "gyroscope": 2}, "rate_hz": 200,
                "requested_rate_hz": {"accelerometer": 200, "gyroscope": 200},
                "measured_rate_hz": {"accelerometer": 16, "gyroscope": 16},
                "report_types": {"accelerometer": "ACCELEROMETER_RAW", "gyroscope": "GYROSCOPE_RAW"},
                "fallback_reason": None,
                "acceleration_mps2": [0, 0, -10], "angular_velocity_dps": [90, 0, -135],
                "acceleration_magnitude_mps2": 10,
                "frame": "oak_imu_sensor", "mount_rotation_deg": 180,
                "axes_note": "Apply the IMU mount transform to express these vectors in the boat body frame.",
                "axes_note": "Apply the IMU mount transform to express these vectors in the boat body frame.",
                "acceleration_includes_gravity": True, "yaw_rate_dps": 135, "yaw_reference": "gravity_aligned_up",
            })
            self.assertEqual({p.name for p in Path(directory).iterdir()},
                             {"oak-imu.json", "oak-preview.jpg", "oak-preview.json"})
            self.assertEqual(publisher.status["imu_state"], "streaming")
            self.assertEqual(publisher.status["imu_published"], 1)
            self.assertEqual(publisher.status["published"], 2)

    def test_imu_creation_and_queue_errors_leave_preview_running(self):
        for failure, state, field, options in (
            ("creation failed", "disabled", "imu_fallback_reason", {"imu_error": RuntimeError("creation failed")}),
            ("queue failed", "failed", "imu_last_error", {"imu_script": [RuntimeError("queue failed")]}),
        ):
            with self.subTest(failure=failure), tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "oak-imu.json"
                publisher, _, shutdown, _ = make_publisher(
                    directory, [FakeFrame(), FakeFrame()], step=0.25, imu_output=path, **options,
                )
                self.assertTrue(publisher.run_once(shutdown))
                self.assertEqual(publisher.status["published"], 2)
                self.assertEqual(publisher.status["imu_state"], state)
                self.assertIn(failure, publisher.status[field])
                self.assertFalse(path.exists())

    def test_start_failure_reopens_without_imu_and_retries_it_on_reconnect(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, dai, shutdown, _ = make_publisher(
                directory, [FakeFrame()], imu_output=Path(directory) / "oak-imu.json",
                start_errors=[RuntimeError("IMU start failed")],
            )
            self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual(dai.calls.count(("start",)), 2)
            self.assertEqual(dai.stop_count, 2)
            self.assertEqual(dai.close_count, 2)
            self.assertEqual(publisher.status["imu_state"], "disabled")
            self.assertIn("IMU start failed", publisher.status["imu_fallback_reason"])
            self.assertEqual(publisher.status["open_failures"], 0)
            shutdown.clear()
            self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual(dai.calls.count(("create", "ImuNode")), 2)
            self.assertEqual(publisher.status["published"], 2)

    def test_failed_fallback_allows_imu_on_next_open(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, dai, shutdown, _ = make_publisher(
                directory, [FakeFrame()], imu_output=Path(directory) / "oak-imu.json",
                start_errors=[RuntimeError("first failure"), RuntimeError("second failure")],
            )
            self.assertFalse(publisher.run_once(shutdown))
            self.assertEqual(publisher.status["state"], "open_failed")
            self.assertEqual(publisher.status["last_error"], "second failure")
            self.assertEqual(publisher.status["open_failures"], 1)
            self.assertEqual(dai.close_count, 2)
            self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual(dai.calls.count(("create", "ImuNode")), 2)
            self.assertEqual(publisher.status["imu_state"], "streaming")

    def test_no_file_is_written_without_samples(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "oak-imu.json"
            publisher, _, shutdown, _ = make_publisher(
                directory, [FakeFrame(), FakeFrame()], step=0.25, imu_output=path,
            )
            self.assertTrue(publisher.run_once(shutdown))
            self.assertFalse(path.exists())
            self.assertEqual(publisher.status["imu_published"], 0)
            self.assertEqual(publisher.status["published"], 2)

    def test_imu_max_rate_negotiation_and_calibrated_gravity(self):
        for rejected, expected in (((), (500, 400)), ((500,), (250, 200)), ((500, 250), (200, 200))):
            with self.subTest(rejected=rejected), tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "oak-imu.json"
                samples = [imu_message(((0, 0, 9.81), (0, 0, math.pi)))]
                publisher, dai, shutdown, _ = make_publisher(
                    directory, [FakeFrame()], step=0.1, imu_output=path, imu_rate="max",
                    calibrated=True, rejected_imu_rates=rejected, imu_script=[samples],
                )
                self.assertTrue(publisher.run_once(shutdown))
                requests = [call[1:] for call in dai.calls if call[0] == "enableIMUSensor"]
                self.assertEqual(requests, [
                    *(("calibrated accelerometer", rate) for rate in rejected),
                    ("calibrated accelerometer", expected[0]), ("calibrated gyroscope", expected[1]),
                ])
                data = json.loads(path.read_bytes())
                self.assertEqual(data["requested_rate_hz"], dict(zip(("accelerometer", "gyroscope"), expected)))
                self.assertEqual(data["measured_rate_hz"], {"accelerometer": 10, "gyroscope": 10})
                self.assertAlmostEqual(data["acceleration_magnitude_mps2"], 9.81)
                self.assertEqual(data["angular_velocity_dps"], [0, 0, 180])
                self.assertEqual(data["frame"], "oak_imu_rdf")

    def test_imu_measured_rate_falls_back_when_firmware_accepts_but_delivers_less(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "oak-imu.json"
            message = imu_message(*[((0, 0, 9.81), (0, 0, 0))] * 25)
            publisher, dai, shutdown, _ = make_publisher(
                directory, [FakeFrame()] * 45, step=0.1, imu_output=path, imu_rate="max",
                calibrated=True, imu_script=[[message]] * 50,
            )
            self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual(dai.close_count, 2)
            self.assertEqual(publisher.status["imu_profile"][0], (250, 200))
            self.assertIn("received accel/gyro", publisher.status["imu_fallback_reason"])

    def test_raw_fallback_retains_measured_acceleration_without_rescaling(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "oak-imu.json"
            publisher, _, shutdown, _ = make_publisher(
                directory, [FakeFrame()], step=0.1, imu_output=path, imu_rate=200,
                calibrated=True, reject_calibrated=True,
                imu_script=[[imu_message(((0, 0, 7.97), (0, 0, -math.pi / 2)))]],
            )
            self.assertTrue(publisher.run_once(shutdown))
            data = json.loads(path.read_bytes())
            self.assertEqual(data["frame"], "oak_imu_sensor")
            self.assertEqual(data["acceleration_magnitude_mps2"], 7.97)
            self.assertEqual(data["angular_velocity_dps"], [0, 0, -90])
            self.assertIn("calibrated report unavailable", data["fallback_reason"])

    def test_imu_counts_distinct_nonempty_reports_across_windows(self):
        def report(time_ms, z):
            return SimpleNamespace(x=0, y=0, z=z, getTimestampDevice=lambda: timedelta(milliseconds=time_ms))

        accel = report(10, 9.81)
        packets = [
            SimpleNamespace(acceleroMeter=accel, gyroscope=report(0, 0)),
            SimpleNamespace(acceleroMeter=accel, gyroscope=report(12, math.pi)),
        ]
        last_reports = {}
        first = oak_preview._ImuWindow(0)
        first.drain(SimpleNamespace(tryGetAll=lambda: [SimpleNamespace(packets=packets)]), last_reports)
        self.assertEqual(first.counts, {"accelerometer": 1, "gyroscope": 1})
        second = oak_preview._ImuWindow(0.1)
        second.drain(SimpleNamespace(tryGetAll=lambda: [SimpleNamespace(packets=packets[-1:])]), last_reports)
        self.assertEqual(second.counts, {"accelerometer": 0, "gyroscope": 0})

    def test_preview_keeps_publishing_while_an_imu_write_is_pending(self):
        with tempfile.TemporaryDirectory() as directory:
            publisher, _, shutdown, _ = make_publisher(
                directory, [FakeFrame(), FakeFrame()], step=0.25, imu_output=Path(directory) / "oak-imu.json",
                imu_script=[[imu_message(((0, 0, 9.8), (0, 0, math.pi)))]],
            )

            def fail_after_preview(*_args):
                if not shutdown.wait(2):
                    raise AssertionError("Preview did not finish while waiting for the IMU write")
                raise OSError("IMU disk write failed")

            with patch.object(publisher, "_write_imu_window", side_effect=fail_after_preview):
                self.assertTrue(publisher.run_once(shutdown))
            self.assertEqual(publisher.status["imu_state"], "failed")
            self.assertEqual(publisher.status["imu_last_error"], "IMU disk write failed")
            self.assertEqual(publisher.status["published"], 2)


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

    def test_cli_validates_imu_path_and_rate(self):
        with tempfile.TemporaryDirectory() as directory, patch("sys.stderr"):
            base = ["--ip", CAMERA_IP, "--output", str(Path(directory) / "oak.jpg")]
            path = Path(directory) / "missing" / "oak-imu.json"
            with patch.object(oak_preview, "_load_depthai") as load:
                self.assertEqual(oak_preview.main([*base, "--imu-output", str(path)]), 2)
                load.assert_not_called()
            with self.assertRaises(SystemExit) as raised:
                oak_preview.main([*base, "--imu-rate", "99"])
            self.assertEqual(raised.exception.code, 2)


if __name__ == "__main__":
    unittest.main()
