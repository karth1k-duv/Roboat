"""ZED stereo calibration loading and calibrated rectification of detection centroids."""

import contextlib
import io
import json
import math
from pathlib import Path
import tempfile
import unittest

from roboat.core.mounts import load_config as load_mounts
from roboat.perception import detector, pipeline, replay, stereo
from roboat.perception.camera_model import load_zed_conf, load_zed_stereo_conf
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

# A factory SN<serial>.conf in the real file's shape (ZED 2i, 2.1 mm), with both eyes and the full
# [STEREO] block. The right eye's principal point is about 7 px right of the left one's at HD, and the
# eyes are rotated by a few milliradians: both are of the size real ZEDs have.
SN_CONF = """\
[LEFT_CAM_2K]
fx=1066.82
fy=1066.47
cx=1100.21
cy=626.551
k1=-0.0543154
k2=0.0274891
p1=0.000141389
p2=-0.000365765
k3=-0.0108573

[RIGHT_CAM_2K]
fx=1068.04
fy=1067.67
cx=1113.94
cy=621.389
k1=-0.0531872
k2=0.0262517
p1=0.000214627
p2=0.000263117
k3=-0.0101438

[LEFT_CAM_FHD]
fx=1066.82
fy=1066.47
cx=956.21
cy=545.551
k1=-0.0543154
k2=0.0274891
p1=0.000141389
p2=-0.000365765
k3=-0.0108573

[RIGHT_CAM_FHD]
fx=1068.04
fy=1067.67
cx=969.94
cy=540.389
k1=-0.0531872
k2=0.0262517
p1=0.000214627
p2=0.000263117
k3=-0.0101438

[LEFT_CAM_HD]
fx=533.41
fy=533.235
cx=638.105
cy=363.2755
k1=-0.0543154
k2=0.0274891
p1=0.000141389
p2=-0.000365765
k3=-0.0108573

[RIGHT_CAM_HD]
fx=534.02
fy=533.835
cx=644.97
cy=360.6945
k1=-0.0531872
k2=0.0262517
p1=0.000214627
p2=0.000263117
k3=-0.0101438

[LEFT_CAM_VGA]
fx=266.705
fy=266.6175
cx=335.0525
cy=187.63775
k1=-0.0543154
k2=0.0274891
p1=0.000141389
p2=-0.000365765
k3=-0.0108573

[RIGHT_CAM_VGA]
fx=267.01
fy=266.9175
cx=338.485
cy=186.34725
k1=-0.0531872
k2=0.0262517
p1=0.000214627
p2=0.000263117
k3=-0.0101438

[STEREO]
Baseline=119.932
TY=0.0207767
TZ=-0.123457
CV_2K=0.00655049
CV_FHD=0.00655049
CV_HD=0.00655049
CV_VGA=0.00655049
RX_2K=0.00186016
RX_FHD=0.00186016
RX_HD=0.00186016
RX_VGA=0.00186016
RZ_2K=-0.000924624
RZ_FHD=-0.000924624
RZ_HD=-0.000924624
RZ_VGA=-0.000924624

[MISC]
Sensor_ID=1
"""


def write_conf(folder, text=SN_CONF):
    path = Path(folder) / "SN12345.conf"
    path.write_text(text, encoding="utf-8")
    return path


def blob(u, v, label="red", area=150):
    return Detection(label, "buoy", u, v, (int(u) - 6, int(v) - 6, 13, 13), area, 0.9)


class StereoConfTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = tmp.name

    def test_reads_both_eyes_and_the_stereo_terms_in_opencv_conventions(self):
        calibration = load_zed_stereo_conf(write_conf(self.folder), 1280, 720)
        left, right = calibration.left, calibration.right
        self.assertEqual((left.fx, left.fy, left.cx, left.cy), (533.41, 533.235, 638.105, 363.2755))
        self.assertEqual((right.fx, right.fy, right.cx, right.cy), (534.02, 533.835, 644.97, 360.6945))
        self.assertEqual(calibration.left_distortion,
                         (-0.0543154, 0.0274891, 0.000141389, -0.000365765, -0.0108573))
        self.assertEqual(calibration.right_distortion,
                         (-0.0531872, 0.0262517, 0.000214627, 0.000263117, -0.0101438))
        # R = Rodrigues(RX, CV, RZ); T = (-Baseline, TY, TZ), millimeters to meters.
        self.assertEqual(calibration.rotation_vector, (0.00186016, 0.00655049, -0.000924624))
        for got, want in zip(calibration.translation_m, (-0.119932, 0.0000207767, -0.000123457)):
            self.assertAlmostEqual(got, want, places=12)
        self.assertAlmostEqual(left.baseline_m, 0.119932)
        self.assertEqual(calibration.source, "zed_conf:SN12345.conf")
        self.assertEqual(load_zed_conf(write_conf(self.folder), 1280, 720), left)

    def test_scales_the_section_for_the_eye_width(self):
        calibration = load_zed_stereo_conf(write_conf(self.folder), 960, 540)  # HD scaled by 0.75
        self.assertAlmostEqual(calibration.right.cx, 644.97 * 0.75)
        self.assertAlmostEqual(calibration.left.fy, 533.235 * 0.75)
        self.assertEqual(calibration.right_distortion[0], -0.0531872)  # distortion does not scale
        vga = load_zed_stereo_conf(write_conf(self.folder), 672, 376)
        self.assertEqual(vga.right.cx, 338.485)

    def test_resolution_specific_ty_tz_win_and_missing_terms_are_zero(self):
        text = SN_CONF.replace("TY=0.0207767\n", "TY=0.0207767\nTY_HD=0.5\n").replace("TZ=-0.123457\n", "")
        text = text.replace("RZ_HD=-0.000924624\n", "").replace("k3=-0.0101438\n\n[LEFT_CAM_VGA]",
                                                                "\n[LEFT_CAM_VGA]")
        calibration = load_zed_stereo_conf(write_conf(self.folder, text), 1280, 720)
        self.assertAlmostEqual(calibration.translation_m[1], 0.0005)
        self.assertEqual(calibration.translation_m[2], 0.0)
        self.assertEqual(calibration.rotation_vector[2], 0.0)
        self.assertEqual(calibration.right_distortion[4], 0.0)

    def test_rejects_missing_or_invalid_values(self):
        cases = {
            "no right eye": SN_CONF.replace("[RIGHT_CAM_HD]", "[RIGHT_CAM_OTHER]"),
            "bad rotation": SN_CONF.replace("CV_HD=0.00655049", "CV_HD=abc"),
            "bad distortion": SN_CONF.replace("cy=360.6945\nk1=-0.0531872", "cy=360.6945\nk1=nan"),
            "no baseline": SN_CONF.replace("Baseline=119.932\n", ""),
            "negative baseline": SN_CONF.replace("Baseline=119.932", "Baseline=-119.932"),
            "no stereo": SN_CONF.replace("[STEREO]", "[OTHER]"),
            "bad right fx": SN_CONF.replace("fx=534.02", "fx=0"),
        }
        for name, text in cases.items():
            with self.subTest(name), self.assertRaises(ValueError):
                load_zed_stereo_conf(write_conf(self.folder, text), 1280, 720)


class ModelSourceStereoTest(unittest.TestCase):
    def test_nominal_zed_gets_the_uncalibrated_fallback(self):
        models = pipeline.ModelSource()
        rectifier = models.stereo("zed_rear", 640, 360)
        self.assertEqual((type(rectifier), rectifier.range_source), (stereo.StereoRectifier, "stereo_uncalibrated"))
        self.assertIs(models.stereo("zed_rear", 640, 360), rectifier)
        self.assertEqual(rectifier.left, models.model("zed_rear", 640, 360))
        with self.assertRaisesRegex(ValueError, "not a stereo camera"):
            models.stereo("oak", 640, 400)

    @unittest.skipUnless(HAVE_CV, "needs numpy and OpenCV")
    def test_calibration_file_gives_a_cached_calibrated_rectifier(self):
        with tempfile.TemporaryDirectory() as folder:
            models = pipeline.ModelSource(zed_calibrations={"zed_front": write_conf(folder)})
            rectifier = models.stereo("zed_front", 1280, 720)
            self.assertIs(models.stereo("zed_front", 1280, 720), rectifier)
        self.assertIsInstance(rectifier, stereo.CalibratedStereoRectifier)
        self.assertEqual(rectifier.range_source, "stereo")
        self.assertAlmostEqual(rectifier.row_tolerance_px, 3.6)
        self.assertAlmostEqual(rectifier.baseline_m, 0.119932, places=6)


@unittest.skipUnless(HAVE_CV, "needs numpy and OpenCV")
class CalibratedRectifierTest(unittest.TestCase):
    """Detections synthesized by projecting known 3D points through both calibrated eyes."""

    POINTS = [
        (0.0, 0.0, 10.0),      # straight ahead at 10 m: about 6 px of true disparity
        (0.0, 0.2, 3.0),
        (3.0, 0.5, 8.0),       # off center, right and low
        (-4.0, -0.6, 12.0),    # off center, left and high
        (8 * math.sin(math.radians(40)), 0.1, 8 * math.cos(math.radians(40))),  # 40 degrees off axis
        (-0.3, 0.4, 20.0),
        (1.0, 0.2, 30.0),
    ]

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.calibration = load_zed_stereo_conf(write_conf(tmp.name), 1280, 720)
        self.rectifier = stereo.build_rectifier(self.calibration)

    def project(self, points, rotation_vector=None, translation_m=None):
        """Pixels in (left, right) for optical-frame points, X_right = R X_left + T as in the calibration."""
        calibration = self.calibration
        rotation_vector = calibration.rotation_vector if rotation_vector is None else rotation_vector
        translation_m = calibration.translation_m if translation_m is None else translation_m
        result = []
        for model, distortion, rvec, tvec in (
                (calibration.left, calibration.left_distortion, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                (calibration.right, calibration.right_distortion, rotation_vector, translation_m)):
            camera = np.array([[model.fx, 0, model.cx], [0, model.fy, model.cy], [0, 0, 1]], np.float64)
            pixels, _ = cv2.projectPoints(np.array(points, np.float64), np.array(rvec, np.float64),
                                          np.array(tvec, np.float64), camera, np.array(distortion, np.float64))
            result.append([tuple(float(c) for c in pixel) for pixel in pixels.reshape(-1, 2)])
        return result

    def test_ranges_within_two_percent_where_raw_disparity_fails(self):
        left, right = self.project(self.POINTS)
        raw_errors = []
        for point, (u_left, v_left), (u_right, v_right) in zip(self.POINTS, left, right):
            with self.subTest(point=point):
                pairs = stereo.match([blob(u_left, v_left)], [blob(u_right, v_right)], self.rectifier)
                self.assertEqual(len(pairs), 1)
                estimate = pairs[0][2]
                true_range = math.dist((0, 0, 0), point)
                self.assertLess(math.dist(estimate, point) / true_range, 0.02)
                self.assertLess(abs(math.dist((0, 0, 0), estimate) - true_range) / true_range, 0.02)
                raw_disparity = u_left - u_right
                raw_depth = (self.calibration.left.fx * self.calibration.left.baseline_m / raw_disparity
                             if raw_disparity > 0 else math.inf)
                raw_errors.append(abs(raw_depth - point[2]) / point[2])
        # The old method (raw u_left - u_right, left intrinsics only) is far off on this camera.
        self.assertGreater(min(raw_errors), 0.3)

    def test_rectified_rows_agree(self):
        left, right = self.project(self.POINTS)
        rows_left = [v for _, v in self.rectifier.rectify_left(left)]
        rows_right = [v for _, v in self.rectifier.rectify_right(right)]
        raw_row_errors = [abs(a[1] - b[1]) for a, b in zip(left, right)]
        self.assertGreater(max(raw_row_errors), 2.0)
        for a, b in zip(rows_left, rows_right):
            self.assertLess(abs(a - b), 0.01)

    def test_principal_point_offsets_of_four_to_eight_pixels(self):
        for offset in (4.0, 6.0, 8.0):
            with self.subTest(offset=offset), tempfile.TemporaryDirectory() as folder:
                text = SN_CONF.replace("cx=644.97", f"cx={638.105 + offset}")
                calibration = load_zed_stereo_conf(write_conf(folder, text), 1280, 720)
                self.calibration, self.rectifier = calibration, stereo.build_rectifier(calibration)
                left, right = self.project([(0.0, 0.0, 10.0), (2.5, 0.3, 10.0)])
                for (u_left, v_left), (u_right, v_right), want in zip(left, right, (10.0, math.hypot(2.5, 0.3, 10))):
                    ((_, _, estimate),) = stereo.match([blob(u_left, v_left)], [blob(u_right, v_right)],
                                                       self.rectifier)
                    self.assertLess(abs(math.dist((0, 0, 0), estimate) - want) / want, 0.02)

    def test_the_convention_matters(self):
        # Projecting with the inverse rotation (the other possible reading of RX/CV/RZ) misranges by far
        # more than 2 %, so the test above really checks the convention.
        inverse = tuple(-value for value in self.calibration.rotation_vector)
        left, right = self.project([(0.0, 0.0, 10.0)], rotation_vector=inverse)
        (u_left, v_left), (u_right, v_right) = left[0], right[0]
        pairs = stereo.match([blob(u_left, v_left)], [blob(u_right, v_right)], self.rectifier,
                             row_tolerance_px=100)
        self.assertTrue(not pairs or abs(pairs[0][2][2] - 10.0) / 10.0 > 0.2)

    def test_undistorted_left_ray(self):
        left, _ = self.project(self.POINTS)
        for point, (u, v) in zip(self.POINTS, left):
            x, y, z = self.rectifier.ray(u, v)
            self.assertEqual(z, 1.0)
            self.assertAlmostEqual(x, point[0] / point[2], places=6)
            self.assertAlmostEqual(y, point[1] / point[2], places=6)

    def test_range_stereo_places_the_point_and_reports_range(self):
        point = (3.0, 0.5, 8.0)
        (u_left, v_left), (u_right, v_right) = (pixels[0] for pixels in self.project([point]))
        (item,) = pipeline.range_stereo([blob(u_left, v_left)], [blob(u_right, v_right)], "zed_front",
                                        self.calibration.left, MOUNTS["zed_front"], CONFIG, rectifier=self.rectifier)
        self.assertEqual(item.range_source, "stereo")
        self.assertAlmostEqual(item.depth_m, 8.0, places=3)
        self.assertAlmostEqual(item.range_m, math.dist((0, 0, 0), point), places=3)
        # zed_front looks along the bow from (0.8636, 0, 0.1016): optical x right is starboard.
        self.assertAlmostEqual(item.starboard_m, 3.0, places=3)
        self.assertAlmostEqual(item.ahead_m, 8.0 + 0.8636, places=3)


@unittest.skipUnless(HAVE_CV, "needs numpy and OpenCV")
class OffAxisReplayTest(unittest.TestCase):
    def test_replay_scores_a_buoy_forty_degrees_off_axis(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            conf = write_conf(tmp)
            calibration = load_zed_stereo_conf(conf, 1280, 720)
            distance = 8.0
            angle = math.radians(40)
            center = (distance * math.sin(angle), 0.0, distance * math.cos(angle))
            sbs = np.full((720, 2560, 3), 128, np.uint8)
            pixels = []
            for offset, model, distortion, rvec, tvec in (
                    (0, calibration.left, calibration.left_distortion, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                    (1280, calibration.right, calibration.right_distortion, calibration.rotation_vector,
                     calibration.translation_m)):
                camera = np.array([[model.fx, 0, model.cx], [0, model.fy, model.cy], [0, 0, 1]], np.float64)
                projected, _ = cv2.projectPoints(np.array([center], np.float64), np.array(rvec, np.float64),
                                                 np.array(tvec, np.float64), camera,
                                                 np.array(distortion, np.float64))
                u, v = (float(c) for c in projected.reshape(2))
                pixels.append((u, v))
                # 1/16 px center so the disc's centroid is the projected buoy center.
                cv2.circle(sbs, (round((u + offset) * 16), round(v * 16)), 13 * 16, (0, 0, 230), -1,
                           cv2.LINE_8, 4)
            images, labels = tmp / "images", tmp / "labels"
            images.mkdir()
            labels.mkdir()
            ok, png = cv2.imencode(".png", sbs)
            self.assertTrue(ok)
            (images / "f1.png").write_bytes(png.tobytes())
            u, v = pixels[0]
            (labels / "f1.txt").write_text(f"0 {u / 1280} {v / 720} {27 / 1280} {27 / 720}\n", encoding="utf-8")
            (tmp / "ranges.csv").write_text(f"image,box_index,range_m\nf1.png,0,{distance}\n", encoding="utf-8")
            output = tmp / "summary.json"
            with contextlib.redirect_stdout(io.StringIO()):
                code = replay.main([str(images), "--stereo", "--labels", str(labels), "--ranges",
                                    str(tmp / "ranges.csv"), "--zed-calibration", f"zed_front={conf}",
                                    "--output", str(output)])
            self.assertEqual(code, 0)
            summary = json.loads(output.read_text(encoding="utf-8"))
        self.assertEqual(summary["detection"], {"precision": 1.0, "recall": 1.0})
        self.assertEqual(summary["range"]["count"], 1)
        # Optical depth would be off by 1 - cos(40 deg) = 23 %; the straight-line range is within 2 %.
        self.assertLess(summary["range"]["mean_abs_rel_error"], 0.02)
        self.assertTrue(summary["acceptance"]["range_error_le_0.10"])


if __name__ == "__main__":
    unittest.main()
