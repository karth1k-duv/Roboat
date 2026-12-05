from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest import mock

from roboat.core.mounts import load_config as load_mounts
from roboat.perception import detector, pipeline
from roboat.perception.camera_model import nominal_from_hfov, nominal_zed2i
from roboat.perception.types import Detection

try:
    import cv2
    import numpy as np
    HAVE_CV = True
except ImportError:
    HAVE_CV = False


ROOT = Path(__file__).resolve().parents[1]
MOUNTS = load_mounts(ROOT / "config" / "sensor-mounts.json").mounts
CONFIG = detector.load_config(ROOT / "config" / "buoy-colors.json")


def with_height(config, name, height_m):
    return replace(config, classes=tuple(replace(item, height_m=height_m) if item.name == name else item
                                         for item in config.classes))


def blob(label, u, v, size=20, score=0.8):
    return Detection(label, "buoy", u, v, (int(u - size / 2), int(v - size / 2), size, size), size * size, score)


class RangeStereoTest(unittest.TestCase):
    def setUp(self):
        self.model = nominal_zed2i(1280, 720)
        self.mount = MOUNTS["zed_front"]

    def test_matched_pair_is_ranged_by_disparity(self):
        left, right = [blob("red", 700, 360)], [blob("red", 670, 361)]
        (item,) = pipeline.range_stereo(left, right, "zed_front", self.model, self.mount, CONFIG)
        self.assertEqual(item.range_source, "stereo_uncalibrated")  # nominal model: pinhole fallback
        self.assertAlmostEqual(item.depth_m, 527 * 0.12 / 30)
        x, y, _ = self.model.ray(700, 360.5)  # rows are averaged across the eyes
        self.assertAlmostEqual(item.range_m, item.depth_m * (x * x + y * y + 1) ** 0.5)
        self.assertEqual(item.camera, "zed_front")
        self.assertGreater(item.ahead_m, item.depth_m)  # the camera sits ahead of the deck center
        self.assertGreater(item.starboard_m, 0)          # right of the image center is starboard
        self.assertEqual(item.bbox, left[0].bbox)

    def test_unmatched_left_uses_size_when_height_known(self):
        config = with_height(CONFIG, "green", 1.0)
        left = [blob("green", 640, 360, size=40)]
        (item,) = pipeline.range_stereo(left, [], "zed_front", self.model, self.mount, config)
        self.assertEqual(item.range_source, "size")
        self.assertAlmostEqual(item.depth_m, 527 * 1.0 / 40)
        self.assertAlmostEqual(item.bearing_deg, 0.0, places=6)

    def test_unmatched_left_without_height_is_unranged(self):
        left = [blob("green", 900, 360)]
        right = [blob("red", 870, 360)]  # different color: no match
        (item,) = pipeline.range_stereo(left, right, "zed_front", self.model, self.mount, CONFIG)
        self.assertIsNone(item.depth_m)
        self.assertIsNone(item.starboard_m)
        self.assertIsNone(item.range_source)
        self.assertGreater(item.bearing_deg, 0)

    def test_right_only_detections_are_dropped(self):
        self.assertEqual(pipeline.range_stereo([], [blob("red", 600, 300)], "zed_front", self.model,
                                               self.mount, CONFIG), [])


class RangeMonoTest(unittest.TestCase):
    def setUp(self):
        self.model = nominal_zed2i(1280, 720)
        self.mount = MOUNTS["zed_front"]

    def test_size_beats_water(self):
        config = with_height(CONFIG, "red", 0.5)
        (item,) = pipeline.range_mono([blob("red", 640, 410, size=25)], "zed_front", self.model, self.mount,
                                      config, water_z_m=-0.3)
        self.assertEqual(item.range_source, "size")
        self.assertAlmostEqual(item.depth_m, 527 * 0.5 / 25)

    def test_water_plane_below_the_horizon(self):
        (item,) = pipeline.range_mono([blob("red", 640, 410)], "zed_front", self.model, self.mount, CONFIG,
                                      water_z_m=-0.3)
        self.assertEqual(item.range_source, "water")
        self.assertAlmostEqual(item.depth_m, (0.1016 + 0.3) * 527 / 50, places=6)
        self.assertAlmostEqual(item.starboard_m, 0.0, places=6)

    def test_unranged_above_the_horizon_or_without_water(self):
        above = pipeline.range_mono([blob("red", 640, 300)], "zed_front", self.model, self.mount, CONFIG,
                                    water_z_m=-0.3)
        no_water = pipeline.range_mono([blob("red", 640, 410)], "zed_front", self.model, self.mount, CONFIG)
        for (item,) in (above, no_water):
            self.assertIsNone(item.depth_m)
            self.assertIsNone(item.range_source)

    def test_oak_points_to_starboard(self):
        model = nominal_from_hfov(640, 400, 127)
        (item,) = pipeline.range_mono([blob("blue", 320, 200)], "oak", model, MOUNTS["oak"], CONFIG)
        self.assertAlmostEqual(item.bearing_deg, 90.0, places=6)


class ShapeChecksTest(unittest.TestCase):
    def test_split_needs_even_width(self):
        with self.assertRaisesRegex(ValueError, "even width"):
            pipeline.split_stereo(SimpleNamespace(shape=(10, 11, 3)))

    def test_model_must_match_the_image(self):
        with self.assertRaisesRegex(ValueError, "1280x720 but the image is 640x360"):
            pipeline.process_mono(SimpleNamespace(shape=(360, 640, 3)), "zed_front", nominal_zed2i(1280, 720),
                                  MOUNTS["zed_front"], CONFIG)


class DetectEyesTest(unittest.TestCase):
    def test_the_right_eye_runs_on_the_executor_while_this_thread_does_the_left(self):
        threads = {}

        def detect(image, config):
            threads[image] = threading.current_thread().name
            return [image]

        with mock.patch.object(detector, "detect", detect):
            self.assertEqual(pipeline.detect_eyes("left", "right", CONFIG), (["left"], ["right"]))
            self.assertEqual(threads["left"], threads["right"])
            with ThreadPoolExecutor(max_workers=2, thread_name_prefix="eyes") as executor:
                self.assertEqual(pipeline.detect_eyes("left", "right", CONFIG, executor=executor),
                                 (["left"], ["right"]))
        self.assertEqual(threads["left"], threading.current_thread().name)
        self.assertTrue(threads["right"].startswith("eyes"))

    def test_an_eye_failure_is_raised(self):
        def detect(image, config):
            if image == "right":
                raise RuntimeError("right eye failed")
            return []

        with mock.patch.object(detector, "detect", detect), ThreadPoolExecutor(max_workers=2) as executor:
            with self.assertRaisesRegex(RuntimeError, "right eye failed"):
                pipeline.detect_eyes("left", "right", CONFIG, executor=executor)


class ModelSourceTest(unittest.TestCase):
    def test_nominal_models_by_camera(self):
        models = pipeline.ModelSource(zed_lens="4mm", oak_hfov_deg=90)
        zed = models.model("zed_rear", 640, 360)
        self.assertEqual((zed.width, zed.height, zed.source), (640, 360, "nominal"))
        self.assertAlmostEqual(zed.fx, 1055 / 2)
        oak = models.model("oak", 640, 400)
        self.assertIsNone(oak.baseline_m)
        self.assertAlmostEqual(oak.fx, 320.0)
        self.assertIs(models.model("zed_rear", 640, 360), zed)

    def test_calibration_file_is_used(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "SN123.conf"
            path.write_text("[LEFT_CAM_HD]\nfx=530\nfy=531\ncx=641\ncy=359\n[STEREO]\nBaseline=119.9\n",
                            encoding="utf-8")
            models = pipeline.ModelSource(zed_calibrations={"zed_front": path})
            model = models.model("zed_front", 1280, 720)
        self.assertEqual(model.source, "zed_conf:SN123.conf")
        self.assertAlmostEqual(model.baseline_m, 0.1199)
        self.assertEqual(models.model("zed_rear", 1280, 720).source, "nominal")


@unittest.skipUnless(HAVE_CV, "needs numpy and OpenCV")
class ProcessPixelTest(unittest.TestCase):
    def test_synthetic_stereo_pair_depth_within_five_percent(self):
        eye_w, eye_h, disparity = 640, 360, 40
        sbs = np.full((eye_h, 2 * eye_w, 3), 128, np.uint8)
        cv2.circle(sbs, (360, 200), 12, (0, 0, 230), -1)
        cv2.circle(sbs, (eye_w + 360 - disparity, 200), 12, (0, 0, 230), -1)
        cv2.circle(sbs, (150, 220), 12, (0, 190, 0), -1)  # left eye only: unranged
        model = nominal_zed2i(eye_w, eye_h)
        observations = pipeline.process_stereo(sbs, "zed_front", model, MOUNTS["zed_front"], CONFIG)
        by_label = {item.label: item for item in observations}
        self.assertEqual(set(by_label), {"red", "green"})
        expected = model.fx * model.baseline_m / disparity
        self.assertEqual(by_label["red"].range_source, "stereo_uncalibrated")
        self.assertLess(abs(by_label["red"].depth_m - expected) / expected, 0.05)
        self.assertIsNone(by_label["green"].depth_m)
        with ThreadPoolExecutor(max_workers=2) as executor:
            concurrent = pipeline.process_stereo(sbs, "zed_front", model, MOUNTS["zed_front"], CONFIG,
                                                 executor=executor)
        self.assertEqual(concurrent, observations)

    def test_executor_and_rectifier_size_check(self):
        from concurrent.futures import ThreadPoolExecutor
        from roboat.perception.stereo import StereoRectifier

        eye_w, eye_h = 640, 360
        sbs = np.full((eye_h, 2 * eye_w, 3), 128, np.uint8)
        cv2.circle(sbs, (360, 200), 12, (0, 0, 230), -1)
        cv2.circle(sbs, (eye_w + 320, 200), 12, (0, 0, 230), -1)
        model = nominal_zed2i(eye_w, eye_h)
        with ThreadPoolExecutor(1) as executor:
            (item,) = pipeline.process_stereo(sbs, "zed_front", model, MOUNTS["zed_front"], CONFIG,
                                              rectifier=StereoRectifier(model), executor=executor)
        self.assertEqual(item.range_source, "stereo_uncalibrated")
        with self.assertRaisesRegex(ValueError, "rectifier is 1280x720 but the eye is 640x360"):
            pipeline.process_stereo(sbs, "zed_front", model, MOUNTS["zed_front"], CONFIG,
                                    rectifier=StereoRectifier(nominal_zed2i(1280, 720)))

    def test_split_returns_halves(self):
        left, right = pipeline.split_stereo(np.zeros((4, 10, 3), np.uint8))
        self.assertEqual((left.shape, right.shape), ((4, 5, 3), (4, 5, 3)))

    def test_mono_with_water_plane(self):
        image = np.full((720, 1280, 3), 128, np.uint8)
        cv2.circle(image, (640, 420), 10, (220, 60, 0), -1)
        (item,) = pipeline.process_mono(image, "zed_front", nominal_zed2i(1280, 720), MOUNTS["zed_front"],
                                        CONFIG, water_z_m=-0.3)
        self.assertEqual((item.label, item.range_source), ("blue", "water"))


if __name__ == "__main__":
    unittest.main()
