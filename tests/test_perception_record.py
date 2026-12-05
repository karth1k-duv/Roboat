import contextlib
import io
import json
import os
from pathlib import Path
import struct
import tempfile
import threading
import unittest
from unittest import mock
import zlib

from roboat.core.records import read_records
from roboat.perception import frames, record

try:
    import cv2
    import numpy as np
    HAVE_CV = True
except ImportError:
    HAVE_CV = False


def jpeg(tag):
    return b"\xff\xd8" + tag.encode() + b"\xff\xd9"


def put_frame(directory, camera, sequence, capture=1_800_000_000.0, mode="HD720"):
    header = {"camera": camera, "sequence": sequence, "capture_seconds": capture, "width": 2560,
              "height": 720, "layout": "side_by_side", "mode": mode}
    data = jpeg(f"{camera}-{sequence}-{capture}")
    frames.write_frame(Path(directory) / f"{camera}.rbf", header, data)
    return data


class RecorderTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.frames = Path(tmp.name) / "frames"
        self.frames.mkdir()
        self.out = Path(tmp.name) / "recording"

    def recorder(self, cameras=("zed_front", "zed_rear")):
        recorder = record.Recorder(self.frames, self.out, cameras, run_id="bench", revision="abc")
        self.addCleanup(recorder.close)
        return recorder

    def index(self):
        with (self.out / "index.jsonl").open(encoding="utf-8") as stream:
            return list(read_records(stream))

    def test_saves_new_frames_unchanged_and_indexes_them(self):
        recorder = self.recorder()
        front = put_frame(self.frames, "zed_front", 7, 1_800_000_000.25)
        self.assertEqual(recorder.poll(), 1)
        self.assertEqual(recorder.poll(), 0)  # unchanged file
        rear = put_frame(self.frames, "zed_rear", 3)
        front2 = put_frame(self.frames, "zed_front", 8)
        self.assertEqual(recorder.poll(), 2)
        self.assertEqual((self.out / "zed_front" / "7.jpg").read_bytes(), front)
        self.assertEqual((self.out / "zed_front" / "8.jpg").read_bytes(), front2)
        self.assertEqual((self.out / "zed_rear" / "3.jpg").read_bytes(), rear)
        recorder.close()
        first, *rest = self.index()
        self.assertEqual((first.run_id, first.source, first.sequence, first.capture_seconds, first.revision,
                          first.kind, first.valid),
                         ("bench", "zed_front", 0, 1_800_000_000.25, "abc", "camera_frame", True))
        self.assertEqual(first.data, {"camera": "zed_front", "path": "zed_front/7.jpg", "width": 2560,
                                      "height": 720, "layout": "side_by_side", "frame_sequence": 7,
                                      "mode": "HD720"})
        self.assertEqual([item.sequence for item in rest], [1, 2])
        self.assertEqual(recorder.counts()["saved"], {"zed_front": 2, "zed_rear": 1})

    def test_raw_frames_are_saved_as_lossless_png(self):
        recorder = self.recorder(["zed_front"])
        width, height = 6, 2
        pixels = bytes((7 * index) % 256 for index in range(width * height * 3))
        header = {"camera": "zed_front", "sequence": 4, "capture_seconds": 1.5, "width": width, "height": height,
                  "layout": "side_by_side", "encoding": "bgr24"}
        frames.write_frame(self.frames / "zed_front.rbf", header, pixels)
        self.assertEqual(recorder.poll(), 1)
        recorder.close()
        png = (self.out / "zed_front" / "4.png").read_bytes()
        self.assertEqual(png[:8], b"\x89PNG\r\n\x1a\n")
        self.assertEqual(self.index()[0].data["path"], "zed_front/4.png")
        # Decode the PNG by hand (stdlib): one IDAT, filter byte 0 per row, RGB order.
        self.assertEqual(struct.unpack(">II", png[16:24]), (width, height))
        start = png.index(b"IDAT")
        length = struct.unpack(">I", png[start - 4:start])[0]
        rows = zlib.decompress(png[start + 4:start + 4 + length])
        stride = width * 3
        rgb = b"".join(rows[row * (stride + 1) + 1:(row + 1) * (stride + 1)] for row in range(height))
        self.assertTrue(all(rows[row * (stride + 1)] == 0 for row in range(height)))
        bgr = bytearray(rgb)
        bgr[0::3], bgr[2::3] = rgb[2::3], rgb[0::3]
        self.assertEqual(bytes(bgr), pixels)

    @unittest.skipUnless(HAVE_CV, "needs numpy and OpenCV")
    def test_raw_png_decodes_in_opencv_like_the_frame(self):
        image = (np.arange(40 * 64 * 3) % 251).astype(np.uint8).reshape(40, 64, 3)
        png = record.png_from_bgr24(64, 40, memoryview(image).cast("B"))
        self.assertTrue(np.array_equal(cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR), image))

    def test_skips_repeated_sequences(self):
        recorder = self.recorder(["zed_front"])
        put_frame(self.frames, "zed_front", 5, 1.0)
        recorder.poll()
        put_frame(self.frames, "zed_front", 5, 2.0)  # rewritten, same sequence
        self.assertEqual(recorder.poll(), 0)
        self.assertEqual(recorder.repeats, 1)

    def test_restarted_exporter_does_not_overwrite(self):
        recorder = self.recorder(["zed_front"])
        first = put_frame(self.frames, "zed_front", 0, 1.0)
        recorder.poll()
        put_frame(self.frames, "zed_front", 1, 2.0)
        recorder.poll()
        again = put_frame(self.frames, "zed_front", 0, 3.0)
        self.assertEqual(recorder.poll(), 1)
        self.assertEqual((self.out / "zed_front" / "0.jpg").read_bytes(), first)
        self.assertEqual((self.out / "zed_front" / "0-1.jpg").read_bytes(), again)
        recorder.close()
        self.assertEqual(self.index()[-1].data["path"], "zed_front/0-1.jpg")

    def test_missing_and_corrupt_files(self):
        recorder = self.recorder()
        (self.frames / "zed_rear.rbf").write_bytes(b"junk")
        with self.assertLogs("roboat.perception.record", "WARNING"):
            self.assertEqual(recorder.poll(), 0)
        self.assertEqual(recorder.poll(), 0)  # the same corrupt file is not recounted
        self.assertEqual(recorder.errors, 1)

    def test_refuses_an_existing_recording_and_bad_ids(self):
        self.recorder().close()
        with self.assertRaisesRegex(ValueError, "already exists"):
            record.Recorder(self.frames, self.out, ["zed_front"], run_id="r", revision="x")
        other = self.out.parent / "other"
        with self.assertRaisesRegex(ValueError, "Camera ids"):
            record.Recorder(self.frames, other, ["../etc"], run_id="r", revision="x")
        with self.assertRaisesRegex(ValueError, "Camera ids"):
            record.Recorder(self.frames, other, [], run_id="r", revision="x")
        with self.assertRaisesRegex(ValueError, "nonempty"):
            record.Recorder(self.frames, other, ["zed_front"], run_id="r", revision=" ")
        self.assertFalse(other.exists())


class RunTest(unittest.TestCase):
    def test_stops_after_the_duration(self):
        recorder = mock.Mock()
        ticks = iter([0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.5])
        record.run(recorder, threading.Event(), fps=1000, duration_s=1.2, monotonic=lambda: next(ticks))
        self.assertEqual(recorder.poll.call_count, 3)

    def test_stops_on_the_event(self):
        stop = threading.Event()
        recorder = mock.Mock()
        recorder.poll.side_effect = stop.set
        record.run(recorder, stop, fps=0.001)
        self.assertEqual(recorder.poll.call_count, 1)


class ArgsAndMainTest(unittest.TestCase):
    def test_defaults_and_limits(self):
        with mock.patch.dict(os.environ, {"ROBOAT_RELEASE": "rel-3"}):
            args = record.parse_args(["--frames", "f", "--out", "o"])
        self.assertEqual((args.cameras, args.fps, args.duration_s, args.revision),
                         (["zed_front", "zed_rear"], 5.0, None, "rel-3"))
        self.assertTrue(args.run_id.startswith("record-"))
        self.assertEqual(record.parse_args(["--frames", "f", "--out", "o", "--camera", "oak"]).cameras, ["oak"])
        for argv in (["--frames", "f"], ["--frames", "f", "--out", "o", "--fps", "0"],
                     ["--frames", "f", "--out", "o", "--fps", "60"],
                     ["--frames", "f", "--out", "o", "--duration-s", "-1"]):
            with self.subTest(argv=argv), mock.patch("sys.stderr", io.StringIO()), self.assertRaises(SystemExit):
                record.parse_args(argv)

    @mock.patch("logging.basicConfig")
    def test_main_records_for_a_duration_and_prints_counts(self, _):
        with tempfile.TemporaryDirectory() as tmp:
            put_frame(tmp, "zed_front", 2)
            out = Path(tmp) / "rec"
            stdout = io.StringIO()
            with contextlib.redirect_stdout(stdout):
                code = record.main(["--frames", tmp, "--out", str(out), "--duration-s", "0.05", "--fps", "30",
                                    "--run-id", "bench-1", "--revision", "abc"])
            self.assertEqual(code, 0)
            counts = json.loads(stdout.getvalue())
            self.assertEqual(counts["saved"], {"zed_front": 1, "zed_rear": 0})
            self.assertTrue((out / "zed_front" / "2.jpg").is_file())
            stderr = io.StringIO()
            with contextlib.redirect_stderr(stderr):
                self.assertEqual(record.main(["--frames", tmp, "--out", str(out), "--duration-s", "0.01"]), 2)
            self.assertIn("already exists", stderr.getvalue())


if __name__ == "__main__":
    unittest.main()
