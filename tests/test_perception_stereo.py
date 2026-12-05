import unittest

from roboat.perception.camera_model import CameraModel, nominal_zed2i
from roboat.perception.geometry import stereo_depth
from roboat.perception.stereo import match
from roboat.perception.types import Detection


MODEL = nominal_zed2i(1280, 720)  # fx 527 px, baseline 0.12 m


def blob(u, v, label="red", area=100):
    return Detection(label, "buoy", u, v, (int(u) - 5, int(v) - 5, 10, 10), area, 0.9)


def disparity_for(depth_m):
    return MODEL.fx * MODEL.baseline_m / depth_m


class StereoMatchTest(unittest.TestCase):
    def test_matches_same_buoy_and_recovers_depth(self):
        d = disparity_for(5.0)
        pairs = match([blob(700.0, 400.0)], [blob(700.0 - d, 401.0)], MODEL)
        self.assertEqual(len(pairs), 1)
        i, j, disparity = pairs[0]
        self.assertEqual((i, j), (0, 0))
        self.assertAlmostEqual(stereo_depth(disparity, MODEL), 5.0)

    def test_pairs_each_buoy_with_its_own_partner(self):
        left = [blob(300.0, 400.0, "green"), blob(700.0, 400.0, "red"), blob(900.0, 300.0, "red")]
        right = [blob(900.0 - disparity_for(8.0), 302.0, "red"),
                 blob(700.0 - disparity_for(5.0), 401.0, "red"),
                 blob(300.0 - disparity_for(3.0), 399.0, "green")]
        self.assertEqual([(i, j) for i, j, _ in match(left, right, MODEL)], [(0, 2), (1, 1), (2, 0)])

    def test_rejects_wrong_label_row_size_and_depth(self):
        d = disparity_for(5.0)
        left = [blob(700.0, 400.0)]
        cases = {
            "label": blob(700.0 - d, 400.0, "green"),
            "row": blob(700.0 - d, 400.0 + 25.0),  # tolerance is max(6, 0.03 * 720) = 21.6 px
            "size": blob(700.0 - d, 400.0, area=40),
            "behind": blob(700.0 + d, 400.0),  # negative disparity
            "too close": blob(700.0 - disparity_for(0.2), 400.0),
            "too far": blob(700.0 - disparity_for(60.0), 400.0),
        }
        for name, right in cases.items():
            with self.subTest(name):
                self.assertEqual(match(left, [right], MODEL), [])

    def test_row_tolerance_override(self):
        d = disparity_for(5.0)
        left, right = [blob(700.0, 400.0)], [blob(700.0 - d, 410.0)]
        self.assertEqual(len(match(left, right, MODEL)), 1)
        self.assertEqual(match(left, right, MODEL, row_tolerance_px=5), [])

    def test_each_detection_used_once_best_first(self):
        d = disparity_for(5.0)
        left = [blob(700.0, 400.0), blob(700.0, 410.0)]
        right = [blob(700.0 - d, 409.0)]
        self.assertEqual([(i, j) for i, j, _ in match(left, right, MODEL)], [(1, 0)])

    def test_needs_baseline(self):
        mono = CameraModel(640, 480, 400.0, 400.0, 320.0, 240.0, None, "test")
        with self.assertRaises(ValueError):
            match([], [], mono)


if __name__ == "__main__":
    unittest.main()
