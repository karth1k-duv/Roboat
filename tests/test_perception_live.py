from concurrent.futures import ThreadPoolExecutor
import io
import json
import os
from pathlib import Path
import signal
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest import mock

from roboat.core.map_snapshot import read_map_snapshot
from roboat.core.records import read_records
from roboat.perception import frames, live
from roboat.perception.types import Observation

try:
    import cv2
    import numpy as np
    HAVE_CV = True
except ImportError:
    HAVE_CV = False


T0 = 1_800_000_000.0


def fake_jpeg(size=8):
    return b"\xff\xd8" + b"x" * size + b"\xff\xd9"


def put_frame(directory, camera, sequence, capture, layout="side_by_side", payload=8):
    header = {"camera": camera, "sequence": sequence, "capture_seconds": capture,
              "width": 1280, "height": 360, "layout": layout}
    frames.write_frame(Path(directory) / f"{camera}.rbf", header, fake_jpeg(payload + sequence))


def put_frame_retry(*args, **kwargs):
    """put_frame while a worker thread may hold the file open (Windows refuses to replace an open file)."""
    deadline = time.monotonic() + 3
    while True:
        try:
            return put_frame(*args, **kwargs)
        except PermissionError:
            if time.monotonic() > deadline:
                raise
            time.sleep(0.005)


def wait_for(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            if predicate():
                return True
        except (OSError, ValueError, StopIteration):  # a snapshot being replaced at this instant
            pass
        time.sleep(0.005)
    return False


def buoy(camera, label="red", starboard=1.0, ahead=5.0, score=0.9):
    return Observation(camera, label, "buoy", 11.3, 5.0, "stereo", starboard, ahead, score, (1, 2, 3, 4))


class Clock:
    def __init__(self, now=T0):
        self.now = now

    def __call__(self):
        return self.now


class FakeProcess:
    def __init__(self, results=None):
        self.calls = []
        self.results = results or {}

    def __call__(self, frame):
        self.calls.append(frame)
        result = self.results.get((frame.camera, frame.sequence), [buoy(frame.camera)])
        if isinstance(result, Exception):
            raise result
        return result


class LiveLoopTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)
        self.output = self.dir / "boat-map.jsonl"
        self.clock = Clock()
        self.process = FakeProcess()

    def make_loop(self, sources=None, **options):
        sources = live.build_sources(self.dir) if sources is None else sources
        loop = live.LiveLoop(sources, self.process, output=self.output, run_id="test", revision="abc123",
                             clock=self.clock, **options)
        self.addCleanup(loop.close)
        return loop

    def snapshot(self):
        lines = self.output.read_text(encoding="utf-8").splitlines()
        self.assertEqual(len(lines), 1)
        return next(read_records(io.StringIO(lines[0])))

    def test_writes_an_invalid_snapshot_every_cycle_without_frames(self):
        loop = self.make_loop()
        for expected in range(3):
            loop.cycle()
            record = self.snapshot()
            self.assertEqual((record.sequence, record.valid, record.data), (expected, False, {"objects": []}))
            self.assertEqual((record.kind, record.source, record.revision), ("boat_map", "perception", "abc123"))
        self.assertEqual(self.process.calls, [])
        self.assertEqual(read_map_snapshot(self.output, self.clock.now)["state"], "stale")

    def test_missing_frame_file_is_tracked_for_slow_polling(self):
        loop = self.make_loop()
        loop.cycle()
        self.assertIn("zed_front", loop.missing)
        put_frame(self.dir, "zed_front", 1, T0 - 0.05)
        loop.cycle()
        self.assertNotIn("zed_front", loop.missing)

    def test_fresh_frame_is_processed_once_and_shown_while_fresh(self):
        put_frame(self.dir, "zed_front", 1, T0 - 0.05)
        loop = self.make_loop()
        record = loop.cycle()
        self.assertTrue(record.valid)
        self.assertEqual(record.capture_seconds, T0 - 0.05)
        (item,) = record.data["objects"]
        self.assertEqual((item["label"], item["starboard_m"], item["ahead_m"], item["cameras"]),
                         ("Red buoy", 1.0, 5.0, ["zed_front"]))
        shown = read_map_snapshot(self.output, self.clock.now)
        self.assertEqual(shown["state"], "current")
        self.assertEqual(len(shown["objects"]), 1)

        self.clock.now += 0.2
        self.assertEqual(len(loop.cycle().data["objects"]), 1)
        self.assertEqual(len(self.process.calls), 1)
        self.assertEqual(self.process.calls[0].layout, "side_by_side")

        self.clock.now += 0.5
        expired = loop.cycle()
        self.assertFalse(expired.valid)
        self.assertEqual(expired.data["objects"], [])
        self.assertEqual(expired.capture_seconds, self.clock.now)
        self.assertEqual(loop.stats["frames"], 1)

    def test_fresh_camera_with_nothing_seen_is_valid_and_empty(self):
        self.process.results[("zed_front", 1)] = []
        put_frame(self.dir, "zed_front", 1, T0)
        record = self.make_loop().cycle()
        self.assertTrue(record.valid)
        self.assertEqual(record.data["objects"], [])

    def test_old_and_future_frames_are_not_processed(self):
        loop = self.make_loop()
        put_frame(self.dir, "zed_front", 1, T0 - 0.6)
        put_frame(self.dir, "zed_rear", 1, T0 + 1.0)
        self.assertFalse(loop.cycle().valid)
        self.assertEqual(self.process.calls, [])
        self.assertEqual(loop.stats["stale"], 2)

    def test_capture_time_is_the_oldest_contributing_frame(self):
        put_frame(self.dir, "zed_front", 4, T0 - 0.1)
        put_frame(self.dir, "zed_rear", 9, T0 - 0.3)
        self.process.results[("zed_rear", 9)] = [buoy("zed_rear", "green", -2.0, -4.0)]
        record = self.make_loop().cycle()
        self.assertEqual(record.capture_seconds, T0 - 0.3)
        self.assertEqual(sorted(item["color"] for item in record.data["objects"]), ["green", "red"])

    def test_a_bad_frame_is_counted_and_the_loop_keeps_going(self):
        log = self.dir / "detections.jsonl"
        loop = self.make_loop(log=log)
        self.process.results[("zed_front", 1)] = RuntimeError("decoder exploded")
        put_frame(self.dir, "zed_front", 1, T0)
        with self.assertLogs("roboat.perception.live", "WARNING") as logs:
            record = loop.cycle()
        self.assertIn("decoder exploded", logs.output[0])
        self.assertFalse(record.valid)
        self.assertEqual(loop.stats["errors"], 1)
        self.assertEqual(self.snapshot().sequence, 0)

        self.clock.now += 0.1
        put_frame(self.dir, "zed_front", 2, self.clock.now)
        self.assertTrue(loop.cycle().valid)
        self.assertEqual(loop.stats["errors"], 1)
        loop.close()
        with log.open(encoding="utf-8") as stream:
            failed, good = list(read_records(stream))
        self.assertEqual((failed.kind, failed.valid, failed.source), ("buoy_detections", False, "zed_front"))
        self.assertIn("RuntimeError: decoder exploded", failed.data["error"])
        self.assertTrue(good.valid)
        self.assertEqual((good.sequence, good.data["frame_sequence"]), (2, 2))
        self.assertEqual(good.data["observations"][0]["label"], "red")
        self.assertGreaterEqual(good.data["latency_s"], 0)

    def test_a_corrupt_frame_file_counts_once(self):
        (self.dir / "zed_front.rbf").write_bytes(b"garbage")
        loop = self.make_loop()
        with self.assertLogs("roboat.perception.live", "WARNING"):
            loop.cycle()
            loop.cycle()
        self.assertEqual(loop.stats["errors"], 1)
        self.assertTrue(self.output.exists())

    def test_rewritten_file_with_the_same_sequence_is_a_repeat(self):
        loop = self.make_loop()
        put_frame(self.dir, "zed_front", 3, T0)
        loop.cycle()
        put_frame(self.dir, "zed_front", 3, T0, payload=40)
        loop.cycle()
        self.assertEqual(len(self.process.calls), 1)
        self.assertEqual(loop.stats["repeats"], 1)

    def test_oak_preview_uses_the_file_time(self):
        preview = self.dir / "oak-preview.jpg"
        preview.write_bytes(fake_jpeg())
        os.utime(preview, ns=(int((T0 - 0.1) * 1e9),) * 2)
        loop = self.make_loop(sources=live.build_sources(oak_preview=preview))
        record = loop.cycle()
        (frame,) = self.process.calls
        self.assertEqual((frame.camera, frame.sequence, frame.layout), ("oak", 0, "mono"))
        self.assertAlmostEqual(frame.capture_seconds, T0 - 0.1, places=6)
        self.assertTrue(record.valid)
        preview.write_bytes(b"not a jpeg at all")
        os.utime(preview, ns=(int(T0 * 1e9),) * 2)
        with self.assertLogs("roboat.perception.live", "WARNING"):
            loop.cycle()
        self.assertEqual(loop.stats["errors"], 1)

    def test_snapshot_write_failure_is_counted(self):
        self.output = self.dir / "missing" / "boat-map.jsonl"
        loop = self.make_loop()
        with self.assertLogs("roboat.perception.live", "WARNING"):
            loop.cycle()
        self.assertEqual(loop.stats["write_failures"], 1)
        self.assertEqual(loop.summary()["cycles"], 1)

    def test_raw_frames_carry_their_encoding_and_size(self):
        header = {"camera": "zed_front", "sequence": 1, "capture_seconds": T0, "width": 4, "height": 2,
                  "layout": "side_by_side", "encoding": "bgr24"}
        frames.write_frame(self.dir / "zed_front.rbf", header, bytes(range(24)))
        self.assertTrue(self.make_loop().cycle().valid)
        (frame,) = self.process.calls
        self.assertEqual((frame.encoding, frame.width, frame.height), ("bgr24", 4, 2))
        self.assertEqual(bytes(frame.payload), bytes(range(24)))

    def test_step_publishes_as_soon_as_a_frame_is_processed(self):
        loop = self.make_loop()
        (front, rear) = loop.sources
        self.assertFalse(loop.step(front))
        self.assertFalse(self.output.exists(), "nothing new, nothing written")
        put_frame(self.dir, "zed_front", 1, T0)
        self.assertTrue(loop.step(front))
        record = self.snapshot()
        self.assertTrue(record.valid)
        self.assertEqual(record.data["objects"][0]["cameras"], ["zed_front"])
        self.assertFalse(loop.step(front))
        put_frame(self.dir, "zed_rear", 1, T0)
        self.process.results[("zed_rear", 1)] = [buoy("zed_rear", "green", -2.0, -4.0)]
        self.assertTrue(loop.step(rear))
        self.assertEqual(sorted(item["color"] for item in self.snapshot().data["objects"]), ["green", "red"])
        self.assertEqual((loop.stats["snapshots"], loop.stats["frames"]), (2, 2))

    def test_heartbeat_publishes_only_when_nothing_else_did(self):
        loop = self.make_loop()
        self.assertTrue(loop.heartbeat(10.0))
        self.assertFalse(self.snapshot().valid)
        self.assertFalse(loop.heartbeat(10.0))
        self.assertTrue(loop.heartbeat(0.0))
        self.assertEqual(self.snapshot().sequence, 1)

    def test_summary_reports_latency(self):
        loop = self.make_loop(timer=iter([0.0, 0.02, 1.0, 1.04]).__next__)
        put_frame(self.dir, "zed_front", 1, T0)
        put_frame(self.dir, "zed_rear", 1, T0)
        loop.cycle()
        summary = loop.summary()
        self.assertEqual(summary["latency_p95_s"], 0.04)
        self.assertEqual(summary["age_p95_s"], 0.0)


class RunTest(unittest.TestCase):
    def test_once_runs_one_cycle_and_survives_a_failing_cycle(self):
        loop = SimpleNamespace(stats={"errors": 0}, cycle=mock.Mock(side_effect=RuntimeError("boom")))
        with self.assertLogs("roboat.perception.live", "ERROR"):
            live.run(loop, threading.Event(), rate_hz=10, once=True)
        self.assertEqual(loop.cycle.call_count, 1)
        self.assertEqual(loop.stats["errors"], 1)



class ThreadedRunTest(unittest.TestCase):
    """The real worker threads and heartbeat, on real files and the real clock."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)
        self.output = self.dir / "boat-map.jsonl"
        self.process = FakeProcess()
        self.loop = live.LiveLoop(live.build_sources(self.dir), self.process, output=self.output,
                                  run_id="test", revision="abc123")
        self.addCleanup(self.loop.close)
        self.stop = threading.Event()
        self.runner = threading.Thread(target=live.run, args=(self.loop, self.stop),
                                       kwargs={"rate_hz": 20, "poll_s": 0.001})

    def start(self):
        self.runner.start()
        self.addCleanup(self.finish)

    def finish(self):
        self.stop.set()
        self.runner.join(5)
        self.assertFalse(self.runner.is_alive())
        self.assertEqual([thread.name for thread in threading.enumerate()
                          if thread.name.startswith("perception-")], [])

    def snapshot(self):
        return json.loads(self.output.read_text(encoding="utf-8"))

    def quiet(self):
        # On Windows a snapshot cannot be replaced while this test reads it; that is counted and logged.
        self.enterContext(mock.patch.object(live.LOGGER, "disabled", True))

    def test_heartbeat_writes_an_invalid_snapshot_without_fresh_frames(self):
        self.quiet()
        self.start()
        self.assertTrue(wait_for(lambda: self.loop.stats["snapshots"] >= 3))
        self.finish()  # Wait for the last atomic replace before opening the file on Windows.
        record = self.snapshot()
        self.assertEqual((record["valid"], record["data"]), (False, {"objects": []}))
        self.assertEqual(self.process.calls, [])

    def test_each_camera_is_processed_by_its_own_thread_and_published_at_once(self):
        self.quiet()
        self.start()
        put_frame_retry(self.dir, "zed_front", 1, time.time())
        self.assertTrue(wait_for(lambda: self.snapshot()["valid"]))
        threads = {}
        original = self.process.__call__

        def record_thread(frame):
            threads.setdefault(frame.camera, threading.current_thread().name)
            return original(frame)

        self.loop.process = record_thread
        self.process.results[("zed_rear", 1)] = [buoy("zed_rear", "green", -2.0, -4.0)]
        put_frame_retry(self.dir, "zed_front", 2, time.time())
        put_frame_retry(self.dir, "zed_rear", 1, time.time())
        self.assertTrue(wait_for(lambda: sorted(item["color"] for item in self.snapshot()["data"]["objects"])
                                 == ["green", "red"]))
        self.assertEqual(threads, {"zed_front": "perception-zed_front", "zed_rear": "perception-zed_rear"})
        self.stop.set()
        self.runner.join(5)
        self.assertGreaterEqual(self.loop.stats["frames"], 3)
        self.assertLessEqual(self.loop.summary()["age_p95_s"], 1.0)

    def test_a_failing_camera_never_stops_the_other_or_itself(self):
        def process(frame):
            if frame.camera == "zed_front" and frame.sequence < 3:
                raise RuntimeError("bad frame")
            return [buoy(frame.camera, "green" if frame.camera == "zed_rear" else "red")]

        self.loop.process = process
        self.start()
        with self.assertLogs("roboat.perception.live", "WARNING"):
            put_frame_retry(self.dir, "zed_front", 1, time.time())
            self.assertTrue(wait_for(lambda: self.loop.stats["errors"] >= 1))
            put_frame_retry(self.dir, "zed_rear", 1, time.time())
            self.assertTrue(wait_for(lambda: [item["color"] for item in self.snapshot()["data"]["objects"]]
                                     == ["green"]))
            put_frame_retry(self.dir, "zed_front", 2, time.time())
            self.assertTrue(wait_for(lambda: self.loop.stats["errors"] >= 2))
        self.quiet()
        put_frame_retry(self.dir, "zed_front", 3, time.time())
        put_frame_retry(self.dir, "zed_rear", 2, time.time())
        self.assertTrue(wait_for(lambda: sorted(item["color"] for item in self.snapshot()["data"]["objects"])
                                 == ["green", "red"]))


class FrameProcessorTest(unittest.TestCase):
    def test_routes_stereo_and_mono_with_eye_sized_models(self):
        calls = []
        models = SimpleNamespace(model=lambda camera, w, h: (camera, w, h),
                                 stereo=lambda camera, w, h: ("rectifier", camera, w, h))
        processor = live.FrameProcessor(
            "config", {"zed_front": "front mount", "zed_rear": "rear mount", "oak": "oak mount"}, models,
            water_z_m=-0.4,
            decode=lambda jpeg: SimpleNamespace(shape=(360, 1280, 3)),
            stereo=lambda *args, rectifier, executor: calls.append(("stereo", args, rectifier, executor)) or [],
            mono=lambda *args, water_z_m: calls.append(("mono", args, water_z_m)) or [])
        self.addCleanup(processor.close)
        processor(live.Frame("zed_front", 1, T0, "side_by_side", b""))
        processor(live.Frame("oak", 1, T0, "mono", b""))
        processor(live.Frame("zed_front", 2, T0, "side_by_side", b""))
        processor(live.Frame("zed_rear", 1, T0, "side_by_side", b""))
        self.assertEqual(calls[0][1][1:4], ("zed_front", ("zed_front", 640, 360), "front mount"))
        self.assertEqual(calls[0][2], ("rectifier", "zed_front", 640, 360))
        self.assertEqual(calls[1][1][1:4], ("oak", ("oak", 1280, 360), "oak mount"))
        self.assertEqual(calls[1][2], -0.4)
        # Each ZED has its own two-worker pool for its eyes, kept across frames.
        self.assertIsInstance(calls[0][3], ThreadPoolExecutor)
        self.assertIs(calls[2][3], calls[0][3])
        self.assertIsNot(calls[3][3], calls[0][3])
        self.assertEqual(calls[0][3]._max_workers, 2)
        processor.close()
        self.assertTrue(calls[0][3]._shutdown)

    @unittest.skipUnless(HAVE_CV, "needs numpy and OpenCV")
    def test_raw_frames_are_wrapped_without_a_copy_or_decode(self):
        image = np.arange(2 * 4 * 3, dtype=np.uint8).reshape(2, 4, 3)
        payload = memoryview(bytearray(image.tobytes()))
        wrapped = live.wrap_bgr24(payload, 4, 2)
        self.assertTrue(np.array_equal(wrapped, image))
        self.assertTrue(np.shares_memory(wrapped, np.frombuffer(payload, np.uint8)))
        processor = live.FrameProcessor("config", {}, None, decode=mock.Mock(side_effect=AssertionError))
        self.assertTrue(np.array_equal(processor.image(live.Frame("zed_front", 1, T0, "side_by_side", payload,
                                                                  "bgr24", 4, 2)), image))

    @unittest.skipUnless(HAVE_CV, "needs numpy and OpenCV")
    def test_default_processor_on_a_real_jpeg(self):
        from roboat.core.mounts import load_config as load_mounts
        from roboat.perception import detector, pipeline

        root = Path(__file__).resolve().parents[1]
        sbs = np.full((360, 1280, 3), 128, np.uint8)
        cv2.circle(sbs, (360, 200), 12, (0, 0, 230), -1)
        cv2.circle(sbs, (640 + 320, 200), 12, (0, 0, 230), -1)
        ok, jpeg = cv2.imencode(".jpg", sbs, [cv2.IMWRITE_JPEG_QUALITY, 95])
        self.assertTrue(ok)
        processor = live.FrameProcessor(detector.load_config(root / "config" / "buoy-colors.json"),
                                        load_mounts(root / "config" / "sensor-mounts.json").mounts,
                                        pipeline.ModelSource())
        self.addCleanup(processor.close)
        (item,) = processor(live.Frame("zed_front", 1, T0, "side_by_side", jpeg.tobytes()))
        self.assertEqual((item.label, item.range_source), ("red", "stereo_uncalibrated"))  # nominal model
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "zed_front.rbf"
            frames.write_frame(path, {"camera": "zed_front", "sequence": 2, "capture_seconds": T0, "width": 1280,
                                      "height": 360, "layout": "side_by_side", "encoding": "bgr24"}, sbs)
            header, payload = frames.read_frame(path)
        (raw,) = processor(live.Frame("zed_front", 2, T0, "side_by_side", payload, frames.encoding(header),
                                      header["width"], header["height"]))
        self.assertEqual((raw.label, raw.range_source), ("red", "stereo_uncalibrated"))
        self.assertAlmostEqual(raw.depth_m, item.depth_m, delta=0.05 * item.depth_m)
        with self.assertRaisesRegex(ValueError, "did not decode"):
            processor(live.Frame("zed_front", 2, T0, "side_by_side", fake_jpeg()))


class ArgsTest(unittest.TestCase):
    def parse_error(self, argv):
        with mock.patch("sys.stderr", io.StringIO()), self.assertRaises(SystemExit):
            live.parse_args(argv)

    def test_defaults(self):
        with mock.patch.dict(os.environ, {"ROBOAT_RELEASE": "rel-7"}):
            args = live.parse_args(["--frames", "/run/roboat-frames", "--output", "map.jsonl"])
        self.assertEqual((args.rate_hz, args.max_age_s, args.run_id, args.zed_lens), (10.0, 0.5, "live", "2.1mm"))
        self.assertEqual(args.poll_s, 0.001)
        self.assertEqual(args.revision, "rel-7")
        self.assertEqual(args.colors, live.DEFAULT_COLORS)
        self.assertTrue(args.colors.is_file())
        self.assertIsNone(args.deck_above_water_m)
        self.assertFalse(args.once)

    def test_revision_falls_back_to_working_tree(self):
        with mock.patch.dict(os.environ, {"ROBOAT_RELEASE": ""}):
            args = live.parse_args(["--oak-preview", "p.jpg", "--output", "m"])
        self.assertEqual(args.revision, "working-tree")

    def test_calibrations(self):
        args = live.parse_args(["--frames", "f", "--output", "m", "--zed-calibration", "zed_front=SN1.conf",
                                "--zed-calibration", "zed_rear=SN2.conf"])
        self.assertEqual(dict(args.zed_calibration), {"zed_front": Path("SN1.conf"), "zed_rear": Path("SN2.conf")})

    def test_rejects_bad_arguments(self):
        for argv in (
            ["--output", "m"],
            ["--frames", "f"],
            ["--frames", "f", "--output", "m", "--zed-calibration", "oak=x.conf"],
            ["--frames", "f", "--output", "m", "--zed-calibration", "zed_front"],
            ["--frames", "f", "--output", "m", "--zed-calibration", "zed_front=a", "--zed-calibration", "zed_front=b"],
            ["--frames", "f", "--output", "m", "--rate-hz", "0"],
            ["--frames", "f", "--output", "m", "--rate-hz", "100"],
            ["--frames", "f", "--output", "m", "--poll-s", "0"],
            ["--frames", "f", "--output", "m", "--poll-s", "2"],
            ["--frames", "f", "--output", "m", "--max-age-s", "3"],
            ["--frames", "f", "--output", "m", "--max-age-s", "nan"],
            ["--frames", "f", "--output", "m", "--oak-hfov-deg", "180"],
            ["--frames", "f", "--output", "m", "--zed-lens", "8mm"],
            ["--frames", "f", "--output", "m", "--deck-above-water-m", "-1"],
            ["--frames", "f", "--output", "m", "--run-id", " "],
        ):
            with self.subTest(argv=argv):
                self.parse_error(argv)


@mock.patch("logging.basicConfig")
class MainTest(unittest.TestCase):
    def test_once_without_frames_writes_an_invalid_snapshot(self, _):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "boat-map.jsonl"
            before = signal.getsignal(signal.SIGINT)
            with self.assertLogs("roboat.perception.live", "INFO"):
                self.assertEqual(live.main(["--frames", tmp, "--output", str(output), "--once",
                                            "--revision", "abc"]), 0)
            self.assertIs(signal.getsignal(signal.SIGINT), before)
            record = json.loads(output.read_text(encoding="utf-8"))
        self.assertEqual((record["kind"], record["valid"], record["revision"]), ("boat_map", False, "abc"))

    def test_sigterm_stops_the_threads_and_restores_the_handlers(self, _):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "boat-map.jsonl"
            before = signal.getsignal(signal.SIGTERM)

            def terminate_when_installed():
                deadline = time.monotonic() + 10
                while signal.getsignal(signal.SIGTERM) is before and time.monotonic() < deadline:
                    time.sleep(0.01)
                if signal.getsignal(signal.SIGTERM) is not before:
                    wait_for(output.exists)
                    signal.raise_signal(signal.SIGTERM)

            sender = threading.Thread(target=terminate_when_installed)
            sender.start()
            with self.assertLogs("roboat.perception.live", "INFO") as logs:
                self.assertEqual(live.main(["--frames", tmp, "--output", str(output), "--revision", "abc"]), 0)
            sender.join(10)
            self.assertIs(signal.getsignal(signal.SIGTERM), before)
            self.assertFalse(json.loads(output.read_text(encoding="utf-8"))["valid"])
        self.assertEqual([thread.name for thread in threading.enumerate() if thread.name.startswith("perception-")],
                         [])
        self.assertTrue(any("detector backend" in line for line in logs.output))
        self.assertTrue(any("perception stopped" in line for line in logs.output))

    def test_missing_mounts_file_falls_back_to_the_repository_default(self, _):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "boat-map.jsonl"
            with self.assertLogs("roboat.perception.live", "INFO") as logs:
                self.assertEqual(live.main(["--frames", tmp, "--output", str(output), "--once",
                                            "--mounts", str(Path(tmp) / "missing.json")]), 0)
            self.assertTrue(output.exists())
        self.assertTrue(any("missing.json not found" in line for line in logs.output))

    def test_bad_calibration_fails_at_startup(self, _):
        with tempfile.TemporaryDirectory() as tmp:
            conf = Path(tmp) / "SN1.conf"
            conf.write_text("[STEREO]\nBaseline=120\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "LEFT_CAM"):
                live.main(["--frames", tmp, "--output", str(Path(tmp) / "m"), "--once",
                           "--zed-calibration", f"zed_front={conf}"])


if __name__ == "__main__":
    unittest.main()
