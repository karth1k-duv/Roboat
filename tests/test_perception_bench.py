import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

try:
    import cv2  # noqa: F401
    import numpy  # noqa: F401
    HAVE_CV = True
except ImportError:
    HAVE_CV = False

from roboat.perception import bench


class ArgsTest(unittest.TestCase):
    def test_defaults_and_limits(self):
        args = bench.parse_args([])
        self.assertEqual((args.resolution, args.iterations, args.json), ("all", 50, False))
        for argv in (["--iterations", "0"], ["--resolution", "hd1080"]):
            with self.subTest(argv=argv), mock.patch("sys.stderr", io.StringIO()), self.assertRaises(SystemExit):
                bench.parse_args(argv)


@unittest.skipUnless(HAVE_CV, "needs numpy and OpenCV")
class BenchTest(unittest.TestCase):
    def test_vga_run_finds_and_stereo_ranges_every_synthetic_buoy(self):
        with tempfile.TemporaryDirectory() as tmp:
            report = bench.run(["vga"], 2, tmp)
            self.assertEqual(list(Path(tmp).iterdir()), [])
        self.assertIn(report["environment"]["detector_backend"], ("cpu", "cuda"))
        (result,) = report["results"]
        self.assertEqual((result["frame"], result["raw_bytes"]), ("1344x376", 1344 * 376 * 3))
        self.assertEqual(result["observations"], len(bench.BUOYS))
        self.assertEqual(result["stereo_ranged"], len(bench.BUOYS))
        self.assertEqual(result["range_source"], "stereo_uncalibrated")  # no ZED calibration file
        self.assertEqual(set(result["stages"]), {
            "export_raw_write", "export_jpeg_encode_write", "read_raw_and_wrap", "read_jpeg_and_decode",
            "detect_one_eye", "detect_eyes_sequential", "detect_eyes_concurrent", "pipeline_raw", "pipeline_jpeg"})
        for numbers in result["stages"].values():
            self.assertGreaterEqual(numbers["p95_ms"], numbers["median_ms"])
        self.assertGreater(result["raw_pipeline_fps"], 0)
        self.assertIn("vga side by side 1344x376", bench.format_report(report))

    def test_main_prints_json(self):
        output = io.StringIO()
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(output):
            self.assertEqual(bench.main(["--resolution", "vga", "--iterations", "1", "--json", "--dir", tmp]), 0)
        self.assertEqual(json.loads(output.getvalue())["results"][0]["resolution"], "vga")


if __name__ == "__main__":
    unittest.main()
