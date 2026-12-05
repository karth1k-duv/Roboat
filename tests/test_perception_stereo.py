from dataclasses import replace
import math
import sys
import unittest
from unittest import mock

from roboat.perception import stereo
from roboat.perception.camera_model import CameraModel, StereoCalibration, nominal_zed2i
from roboat.perception.stereo import StereoRectifier, build_rectifier, match
from roboat.perception.types import Detection


MODEL = nominal_zed2i(1280, 720)  # fx 527 px, baseline 0.12 m


def blob(u, v, label="red", area=100):
    return Detection(label, "buoy", u, v, (int(u) - 5, int(v) - 5, 10, 10), area, 0.9)


def disparity_for(depth_m):
    return MODEL.fx * MODEL.baseline_m / depth_m


def project(model, point, offset_x_m=0.0):
    """Pinhole pixel of an optical-frame point, for an eye offset_x_m to the right of the left eye."""
    x, y, z = point
    return model.cx + model.fx * (x - offset_x_m) / z, model.cy + model.fy * y / z


class StereoMatchTest(unittest.TestCase):
    def test_matches_same_buoy_and_recovers_depth(self):
        d = disparity_for(5.0)
        pairs = match([blob(700.0, 400.0)], [blob(700.0 - d, 401.0)], MODEL)
        self.assertEqual(len(pairs), 1)
        i, j, point = pairs[0]
        self.assertEqual((i, j), (0, 0))
        self.assertAlmostEqual(point[2], 5.0)
        self.assertAlmostEqual(point[0], (700.0 - MODEL.cx) * 5.0 / MODEL.fx)
        self.assertAlmostEqual(point[1], (400.5 - MODEL.cy) * 5.0 / MODEL.fy)  # mean of the two rows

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
            "row": blob(700.0 - d, 400.0 + 25.0),  # uncalibrated tolerance is max(6, 0.03 * 720) = 21.6 px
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
        with self.assertRaises(ValueError):
            StereoRectifier(mono)


class PinholeFallbackTest(unittest.TestCase):
    """Without a calibration or OpenCV: each eye's own principal point and focal length, nothing else."""

    def setUp(self):
        # The right eye's principal point sits 6 px right and 3 px down of the left eye's.
        self.left = MODEL
        self.right = replace(MODEL, fx=529.0, fy=529.0, cx=MODEL.cx + 6.0, cy=MODEL.cy + 3.0)
        self.rectifier = StereoRectifier(self.left, self.right)

    def test_ranges_with_each_eyes_own_principal_point(self):
        for point in [(0.0, 0.0, 10.0), (3.0, 0.4, 8.0), (-5.0, -0.5, 15.0), (0.5, 0.2, 2.0)]:
            with self.subTest(point=point):
                u_left, v_left = project(self.left, point)
                u_right, v_right = project(self.right, point, MODEL.baseline_m)
                ((i, j, estimate),) = match([blob(u_left, v_left)], [blob(u_right, v_right)], self.rectifier)
                for got, want in zip(estimate, point):
                    self.assertAlmostEqual(got, want, places=9)
                # The old raw u_left - u_right with the left intrinsics is far off at 10 m and beyond.
                if point[2] >= 10:
                    raw = MODEL.fx * MODEL.baseline_m / (u_left - u_right)
                    self.assertGreater(abs(raw - point[2]) / point[2], 0.3)

    def test_is_marked_uncalibrated_with_the_loose_row_tolerance(self):
        self.assertFalse(self.rectifier.calibrated)
        self.assertEqual(self.rectifier.range_source, "stereo_uncalibrated")
        self.assertAlmostEqual(self.rectifier.row_tolerance_px, 21.6)
        self.assertEqual(self.rectifier.ray(MODEL.cx, MODEL.cy), (0.0, 0.0, 1.0))

    def test_rows_compared_after_rectification(self):
        point = (1.0, 0.0, 10.0)
        u_left, v_left = project(self.left, point)
        u_right, v_right = project(self.right, point, MODEL.baseline_m)
        self.assertAlmostEqual(v_right - v_left, 3.0)  # raw rows differ by the cy offset
        self.assertEqual(len(match([blob(u_left, v_left)], [blob(u_right, v_right)], self.rectifier,
                                   row_tolerance_px=0.5)), 1)

    def test_build_without_opencv_falls_back(self):
        calibration = StereoCalibration(self.left, self.right, (0.0,) * 5, (0.0,) * 5, (0.0, 0.0, 0.0),
                                        (-0.12, 0.0, 0.0), "zed_conf:SN1.conf")
        with mock.patch.dict(sys.modules, {"cv2": None}):
            rectifier = build_rectifier(calibration)
        self.assertIs(type(rectifier), StereoRectifier)
        self.assertEqual(rectifier.range_source, "stereo_uncalibrated")
        self.assertEqual((rectifier.right.cx, rectifier.left.cx), (self.right.cx, self.left.cx))

    def test_point_needs_positive_disparity(self):
        self.assertIsNone(self.rectifier.point((600.0, 300.0), (600.0, 300.0)))
        self.assertIsNone(self.rectifier.point((600.0, 300.0), (601.0, 300.0)))
        self.assertIsNone(self.rectifier.point((math.nan, 300.0), (601.0, 300.0)))
        self.assertEqual(stereo.RANGE_SOURCE_CALIBRATED, "stereo")


if __name__ == "__main__":
    unittest.main()
