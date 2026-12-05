import contextlib
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

from roboat.core.records import Record, write_record
from roboat.perception import frames, record, replay
from roboat.perception.types import Observation

try:
    import cv2
    import numpy as np
    HAVE_CV = True
except ImportError:
    HAVE_CV = False


NAMES = ["red", "orange", "yellow", "green", "blue", "purple"]


def observation(label, bbox, range_m=None, depth_m=None):
    """An observation on the optical axis unless depth_m says otherwise."""
    depth_m = range_m if depth_m is None else depth_m
    return Observation("zed_front", label, "buoy", 0.0, depth_m, None if depth_m is None else "stereo",
                       None, None, 0.9, bbox, range_m)


class InputTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)

    def test_folder_of_images(self):
        for name in ("b.png", "a.jpg", "c.JPEG", "notes.txt"):
            (self.dir / name).write_bytes(b"x")
        items = replay.load_input(self.dir)
        self.assertEqual([item.key for item in items], ["a", "b", "c"])
        self.assertEqual({(item.camera, item.layout) for item in items}, {("zed_front", "mono")})
        stereo = replay.load_input(self.dir, stereo=True, camera="zed_rear")
        self.assertEqual({(item.camera, item.layout) for item in stereo}, {("zed_rear", "side_by_side")})

    def test_folder_keys_must_be_unique(self):
        (self.dir / "a.jpg").write_bytes(b"x")
        (self.dir / "a.png").write_bytes(b"x")
        with self.assertRaisesRegex(ValueError, "share label keys: a"):
            replay.load_input(self.dir)

    def test_empty_or_missing_input(self):
        with self.assertRaisesRegex(ValueError, "no images"):
            replay.load_input(self.dir)
        with self.assertRaisesRegex(ValueError, "not a directory"):
            replay.load_input(self.dir / "missing")

    def test_recording_from_the_recorder(self):
        frames_dir, out = self.dir / "frames", self.dir / "rec"
        frames_dir.mkdir()
        recorder = record.Recorder(frames_dir, out, ["zed_front"], run_id="r", revision="x")
        header = {"camera": "zed_front", "sequence": 12, "capture_seconds": 5.0, "width": 2560, "height": 720,
                  "layout": "side_by_side"}
        frames.write_frame(frames_dir / "zed_front.rbf", header, b"\xff\xd8ab\xff\xd9")
        recorder.poll()
        recorder.close()
        (item,) = replay.load_input(out)
        self.assertEqual((item.key, item.camera, item.layout), ("zed_front_12", "zed_front", "side_by_side"))
        self.assertEqual(item.path, (out / "zed_front" / "12.jpg").resolve())

    def write_index(self, *data, kind="camera_frame"):
        with (self.dir / "index.jsonl").open("w", encoding="utf-8") as stream:
            for number, item in enumerate(data):
                write_record(stream, Record("r", "zed_front", number, 1.0, "x", kind, True, item))

    def test_recording_paths_stay_inside(self):
        for path in ("../outside.jpg", "/abs.jpg", "zed_front/../../x.jpg"):
            with self.subTest(path=path):
                self.write_index({"camera": "zed_front", "path": path, "layout": "mono"})
                with self.assertRaisesRegex(ValueError, "leaves the recording"):
                    replay.load_input(self.dir)

    def test_recording_validates_fields_and_skips_other_kinds(self):
        self.write_index({"camera": "zed_front", "path": "a.jpg", "layout": "fisheye"})
        with self.assertRaisesRegex(ValueError, "known layout"):
            replay.load_input(self.dir)
        self.write_index({"objects": []}, kind="boat_map")
        with self.assertRaisesRegex(ValueError, "no images"):
            replay.load_input(self.dir)


class LabelsTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)

    def write(self, name, text):
        path = self.dir / name
        path.write_text(text, encoding="utf-8")
        return path

    def test_names(self):
        self.assertEqual(replay.load_names(self.write("n.txt", "red\n\n green \n")), ["red", "green"])
        with self.assertRaisesRegex(ValueError, "repeats"):
            replay.load_names(self.write("n.txt", "red\nred\n"))
        with self.assertRaisesRegex(ValueError, "no class names"):
            replay.load_names(self.write("n.txt", "\n"))

    def test_ranges(self):
        path = self.write("r.csv", "image,box_index,range_m\nf1.jpg,0,4.5\nf1,1,10\n\nzed_front_3,0,2\n")
        self.assertEqual(replay.load_ranges(path), {("f1", 0): 4.5, ("f1", 1): 10.0, ("zed_front_3", 0): 2.0})
        for text, message in (("f1,0\n", "line 1: expected"), ("f1,-1,3\n", "nonnegative"),
                              ("f1,0,0\n", "positive"), ("f1,0,nan\n", "positive"), ("f1,x,3\n", "line 1"),
                              ("f1,0,3\nf1.png,0,4\n", "line 2: duplicate"), (",0,3\n", "image is empty")):
            with self.subTest(text=text):
                with self.assertRaisesRegex(ValueError, message):
                    replay.load_ranges(self.write("r.csv", text))

    def test_truth_with_ranges(self):
        self.write("f1.txt", "0 0.5 0.5 0.1 0.2\n3 0.25 0.5 0.05 0.1\n")
        truth = replay.load_truth(self.dir, "f1", NAMES, 640, 360, {("f1", 1): 7.0, ("f2", 0): 1.0})
        self.assertEqual(truth, [{"label": "red", "bbox": (288, 144, 64, 72)},
                                 {"label": "green", "bbox": (144, 162, 32, 36), "range_m": 7.0}])
        self.assertIsNone(replay.load_truth(self.dir, "missing", NAMES, 640, 360, {}))
        with self.assertRaisesRegex(ValueError, "box 5 but f1.txt has 2 boxes"):
            replay.load_truth(self.dir, "f1", NAMES, 640, 360, {("f1", 5): 3.0})
        self.write("bad.txt", "9 0.5 0.5 0.1 0.1\n")
        with self.assertRaisesRegex(ValueError, "bad.txt: Invalid YOLO label on line 1"):
            replay.load_truth(self.dir, "bad", NAMES, 640, 360, {})


class ScoreTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.labels = Path(tmp.name)
        (self.labels / "f1.txt").write_text("0 0.5 0.5 0.1 0.2\n3 0.25 0.5 0.05 0.1\n", encoding="utf-8")
        (self.labels / "f2.txt").write_text("", encoding="utf-8")

    def results(self):
        return [
            ("f1", (640, 360), [observation("red", (288, 144, 64, 72), 4.4, depth_m=3.0),
                                observation("blue", (144, 162, 32, 36))], 0.03),
            ("f2", (640, 360), [observation("yellow", (10, 10, 20, 20))], 0.05),
            ("f3", (640, 360), [observation("red", (10, 10, 20, 20), 3.0)], 0.2),  # no label file
        ]

    def test_scores_labeled_frames_and_times_all(self):
        summary = replay.score(self.results(), labels_dir=self.labels, names=NAMES, ranges={("f1", 0): 4.0})
        self.assertEqual(summary["frames"], 3)
        self.assertEqual(summary["detection"], {"precision": 2 / 3, "recall": 1.0})
        self.assertEqual(summary["color_accuracy"], 0.5)
        self.assertEqual(summary["range"]["count"], 1)
        self.assertAlmostEqual(summary["range"]["mean_abs_rel_error"], 0.1)
        self.assertEqual(summary["latency_s"]["p95"], 0.2)
        self.assertEqual(summary["replay"], {"images": 3, "labeled_frames": 2, "detections": 4,
                                             "ranged_detections": 2})
        self.assertFalse(summary["acceptance"]["color_accuracy_ge_0.98"])
        json.dumps(summary, allow_nan=False)

    def test_without_labels_only_latency_is_scored(self):
        summary = replay.score(self.results())
        self.assertIsNone(summary["detection"]["precision"])
        self.assertIsNone(summary["color_accuracy"])
        self.assertEqual(summary["replay"]["labeled_frames"], 0)
        self.assertAlmostEqual(summary["latency_s"]["mean"], 0.28 / 3)

    def test_ranges_must_name_labeled_replayed_frames(self):
        with self.assertRaisesRegex(ValueError, "not replayed: f9"):
            replay.score(self.results(), labels_dir=self.labels, names=NAMES, ranges={("f9", 0): 1.0})
        with self.assertRaisesRegex(ValueError, "without a label file: f3"):
            replay.score(self.results(), labels_dir=self.labels, names=NAMES, ranges={("f3", 0): 1.0})


class ReplayLoopTest(unittest.TestCase):
    def test_runs_the_analyzer_and_writes_outputs(self):
        items = [replay.ReplayItem("a", Path("a.jpg"), "zed_front", "mono")]
        left = SimpleNamespace(shape=(360, 640, 3))
        written = []
        results = replay.replay(items, lambda item: (left, ["obs"], 0.01), export_dir=Path("out"),
                                write=lambda path, image: written.append((path, image)))
        self.assertEqual(results, [("a", (640, 360), ["obs"], 0.01)])
        self.assertEqual(written, [(Path("out") / "a.png", left)])


class ArgsAndMainTest(unittest.TestCase):
    def test_args(self):
        args = replay.parse_args(["rec", "--labels", "l", "--ranges", "r.csv", "--stereo"])
        self.assertEqual((args.input, args.labels, args.ranges, args.stereo), (Path("rec"), Path("l"),
                                                                                Path("r.csv"), True))
        for argv in (["rec", "--ranges", "r.csv"], ["rec", "--names", "n.txt"], ["rec", "--oak-hfov-deg", "200"],
                     []):
            with self.subTest(argv=argv), mock.patch("sys.stderr", io.StringIO()), self.assertRaises(SystemExit):
                replay.parse_args(argv)

    def test_main_reports_input_errors(self):
        with tempfile.TemporaryDirectory() as tmp:
            stderr = io.StringIO()
            with contextlib.redirect_stderr(stderr):
                self.assertEqual(replay.main([str(Path(tmp) / "missing")]), 2)
            self.assertIn("not a directory", stderr.getvalue())
            (Path(tmp) / "a.jpg").write_bytes(b"x")
            with contextlib.redirect_stderr(io.StringIO()) as stderr:
                self.assertEqual(replay.main([tmp, "--camera", "nope"]), 2)
            self.assertIn("No sensor mount for nope", stderr.getvalue())

    @unittest.skipUnless(HAVE_CV, "needs numpy and OpenCV")
    def test_end_to_end_on_synthetic_stereo_images(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            images, labels = tmp / "images", tmp / "labels"
            images.mkdir()
            labels.mkdir()
            sbs = np.full((360, 1280, 3), 128, np.uint8)
            cv2.circle(sbs, (360, 200), 12, (0, 0, 230), -1)
            cv2.circle(sbs, (640 + 320, 200), 12, (0, 0, 230), -1)
            ok, png = cv2.imencode(".png", sbs)
            self.assertTrue(ok)
            (images / "frame1.png").write_bytes(png.tobytes())
            # Red buoy, left eye: center (360, 200), 25 px box, 0.79 m away (fx 263.5, B 0.12, d 40).
            (labels / "frame1.txt").write_text(f"0 {360 / 640} {200 / 360} {25 / 640} {25 / 360}\n",
                                               encoding="utf-8")
            (tmp / "ranges.csv").write_text("frame1.png,0,0.79\n", encoding="utf-8")
            output = tmp / "summary.json"
            stdout = io.StringIO()
            with contextlib.redirect_stdout(stdout):
                code = replay.main([str(images), "--stereo", "--labels", str(labels), "--ranges",
                                    str(tmp / "ranges.csv"), "--annotate", str(tmp / "annotated"),
                                    "--export-left", str(tmp / "left"), "--output", str(output)])
            self.assertEqual(code, 0)
            summary = json.loads(output.read_text(encoding="utf-8"))
            self.assertEqual(json.loads(stdout.getvalue()), summary)
            self.assertEqual(summary["color_accuracy"], 1.0)
            self.assertEqual(summary["detection"], {"precision": 1.0, "recall": 1.0})
            self.assertLess(summary["range"]["mean_abs_rel_error"], 0.05)
            self.assertTrue((tmp / "annotated" / "frame1.jpg").is_file())
            left = cv2.imdecode(np.fromfile(str(tmp / "left" / "frame1.png"), np.uint8), cv2.IMREAD_COLOR)
            self.assertEqual(left.shape, (360, 640, 3))


if __name__ == "__main__":
    unittest.main()
