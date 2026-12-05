import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from roboat.core.mounts import REPO_DEFAULT, Mount, load_config
from roboat.perception.camera_model import CameraModel, load_zed_conf, nominal_from_hfov, nominal_zed2i
from roboat.perception.geometry import (
    bearing_deg, boat_point, map_coordinates, observe, optical_to_body, size_depth, stereo_depth,
    water_depth,
)
from roboat.perception.types import Detection


ZED_FRONT = Mount("zed_front", (0.8636, 0.0, 0.1016), (0.0, 0.0, 0.0))
ZED_REAR = Mount("zed_rear", (-1.0541, 0.0, 0.0762), (0.0, 0.0, math.pi))
OAK = Mount("oak", (0.0, -0.508, 0.0127), (0.0, 0.0, math.radians(-90)))
MODEL = CameraModel(1280, 720, 500.0, 500.0, 640.0, 360.0, 0.12, "test")

# Shortened Stereolabs factory calibration in the real file's shape.
SN_CONF = """\
[LEFT_CAM_2K]
fx=1066.82
fy=1066.47
cx=1103.21
cy=627.551
k1=-0.0543154
k2=0.0274891
p1=0.000141389
p2=-0.000365765
k3=-0.0108573

[RIGHT_CAM_2K]
fx=1068.03
fy=1067.67
cx=1104.94
cy=629.389

[LEFT_CAM_FHD]
fx=1066.82
fy=1066.47
cx=959.21
cy=546.551

[LEFT_CAM_HD]
fx=533.41
fy=533.235
cx=638.105
cy=363.2755
k1=-0.0543154

[LEFT_CAM_VGA]
fx=266.705
fy=266.6175
cx=335.0525
cy=187.63775

[STEREO]
Baseline=119.932
TY_2K=-0.00927
CV_2K=0.00374
RX_2K=-0.00168

[MISC]
Sensor_ID=1
"""


def detection(u, v, label="red", score=0.9):
    return Detection(label, "buoy", u, v, (int(u) - 5, int(v) - 5, 10, 10), 80, score)


class AxisConventionTest(unittest.TestCase):
    def test_optical_to_body_axes(self):
        self.assertEqual(optical_to_body((1.0, 2.0, 3.0)), (3.0, -1.0, -2.0))

    def test_point_ahead_of_front_camera(self):
        x, y, z = boat_point(ZED_FRONT, (0.0, 0.0, 5.0))
        self.assertAlmostEqual(x, 0.8636 + 5.0)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(z, 0.1016)
        starboard, ahead = map_coordinates((x, y, z))
        self.assertAlmostEqual(starboard, 0.0)
        self.assertAlmostEqual(ahead, 5.8636)

    def test_right_of_front_camera_is_starboard_and_down_is_lower(self):
        x, y, z = boat_point(ZED_FRONT, (1.0, 0.5, 4.0))
        starboard, _ = map_coordinates((x, y, z))
        self.assertAlmostEqual(starboard, 1.0)
        self.assertAlmostEqual(z, 0.1016 - 0.5)

    def test_rear_camera_looks_aft(self):
        starboard, ahead = map_coordinates(boat_point(ZED_REAR, (0.0, 0.0, 3.0)))
        self.assertAlmostEqual(ahead, -1.0541 - 3.0)
        self.assertAlmostEqual(starboard, 0.0)
        # To the rear camera's right is the boat's port side.
        starboard, _ = map_coordinates(boat_point(ZED_REAR, (1.0, 0.0, 3.0)))
        self.assertAlmostEqual(starboard, -1.0)

    def test_yaw_minus_90_looks_to_starboard(self):
        starboard, ahead = map_coordinates(boat_point(OAK, (0.0, 0.0, 2.0)))
        self.assertAlmostEqual(starboard, 2.508)
        self.assertAlmostEqual(ahead, 0.0)

    def test_repo_mounts_match_the_conventions(self):
        mounts = load_config(REPO_DEFAULT).mounts
        _, ahead = map_coordinates(boat_point(mounts["zed_front"], (0.0, 0.0, 5.0)))
        self.assertGreater(ahead, 5.0)
        _, ahead = map_coordinates(boat_point(mounts["zed_rear"], (0.0, 0.0, 5.0)))
        self.assertLess(ahead, -5.0)

    def test_bearing_is_clockwise_from_bow(self):
        self.assertAlmostEqual(bearing_deg(0.0, 1.0), 0.0)
        self.assertAlmostEqual(bearing_deg(1.0, 0.0), 90.0)
        self.assertAlmostEqual(bearing_deg(-1.0, 0.0), -90.0)
        self.assertEqual(bearing_deg(0.0, -1.0), 180.0)
        self.assertEqual(bearing_deg(-0.0, -1.0), 180.0)


class RangingTest(unittest.TestCase):
    def test_stereo_depth(self):
        self.assertAlmostEqual(stereo_depth(12.0, MODEL), 500.0 * 0.12 / 12.0)
        for bad in (0, -3.0, math.inf, math.nan):
            self.assertIsNone(stereo_depth(bad, MODEL))
        mono = CameraModel(640, 480, 400.0, 400.0, 320.0, 240.0, None, "test")
        self.assertIsNone(stereo_depth(10.0, mono))

    def test_size_depth(self):
        self.assertAlmostEqual(size_depth(50, 0.5, MODEL), 5.0)
        self.assertIsNone(size_depth(0, 0.5, MODEL))
        self.assertIsNone(size_depth(50, None, MODEL))

    def test_water_plane_hit_below_horizon(self):
        # Ray 0.1 down per meter from 0.1016 m above deck to a plane 0.3 m below deck.
        depth = water_depth(640.0, 360.0 + 50.0, MODEL, ZED_FRONT, -0.3)
        self.assertAlmostEqual(depth, 0.4016 / 0.1)

    def test_water_plane_with_pitched_camera(self):
        pitched = Mount("zed_front", (0.8636, 0.0, 0.1016), (0.0, math.radians(10), 0.0))
        depth = water_depth(640.0, 360.0, MODEL, pitched, -0.3)
        # Positive pitch tilts the optical axis down; the z == 1 ray drops sin(10 deg) per unit depth.
        self.assertAlmostEqual(depth, 0.4016 / math.sin(math.radians(10)))

    def test_water_plane_misses(self):
        self.assertIsNone(water_depth(640.0, 360.0, MODEL, ZED_FRONT, -0.3))  # horizon
        self.assertIsNone(water_depth(640.0, 300.0, MODEL, ZED_FRONT, -0.3))  # sky
        self.assertIsNone(water_depth(640.0, 360.5, MODEL, ZED_FRONT, -0.3))  # beyond 60 m
        self.assertIsNone(water_depth(640.0, 720.0, MODEL, ZED_FRONT, 0.09))  # closer than 0.3 m
        self.assertIsNone(water_depth(640.0, 500.0, MODEL, ZED_FRONT, 0.5))  # camera below plane


class ObserveTest(unittest.TestCase):
    def test_ranged_observation_ahead(self):
        observation = observe(detection(640.0, 360.0), "zed_front", MODEL, ZED_FRONT,
                              depth_m=6.0, range_source="stereo")
        self.assertAlmostEqual(observation.ahead_m, 6.8636)
        self.assertAlmostEqual(observation.starboard_m, 0.0)
        self.assertAlmostEqual(observation.bearing_deg, 0.0)
        self.assertEqual((observation.range_source, observation.depth_m), ("stereo", 6.0))
        self.assertEqual((observation.camera, observation.label, observation.kind), ("zed_front", "red", "buoy"))

    def test_ranged_observation_right_of_camera(self):
        observation = observe(detection(890.0, 360.0), "zed_front", MODEL, ZED_FRONT,
                              depth_m=4.0, range_source="size")
        self.assertAlmostEqual(observation.starboard_m, 2.0)
        self.assertGreater(observation.bearing_deg, 0)

    def test_unranged_observation_has_bearing_only(self):
        observation = observe(detection(1140.0, 360.0), "zed_front", MODEL, ZED_FRONT, range_source="stereo")
        self.assertAlmostEqual(observation.bearing_deg, 45.0)
        self.assertIsNone(observation.starboard_m)
        self.assertIsNone(observation.ahead_m)
        self.assertIsNone(observation.range_source)
        rear = observe(detection(640.0, 360.0), "zed_rear", MODEL, ZED_REAR)
        self.assertAlmostEqual(rear.bearing_deg, 180.0)

    def test_range_is_straight_line_from_the_optical_center(self):
        on_axis = observe(detection(640.0, 360.0), "zed_front", MODEL, ZED_FRONT, depth_m=6.0)
        self.assertAlmostEqual(on_axis.range_m, 6.0)
        # 40 degrees right of the axis: depth z is the range times cos(40 deg).
        u = 640.0 + 500.0 * math.tan(math.radians(40))
        off_axis = observe(detection(u, 360.0), "zed_front", MODEL, ZED_FRONT,
                           depth_m=10.0 * math.cos(math.radians(40)), range_source="stereo")
        self.assertAlmostEqual(off_axis.range_m, 10.0)
        self.assertAlmostEqual(off_axis.depth_m, 7.66044443, places=6)
        # Off axis in both directions: range = depth * |(x/z, y/z, 1)|.
        corner = observe(detection(1140.0, 110.0), "zed_front", MODEL, ZED_FRONT, depth_m=4.0)
        self.assertAlmostEqual(corner.range_m, 4.0 * math.sqrt(1.0 + 0.25 + 1.0))
        self.assertIsNone(observe(detection(640.0, 360.0), "zed_front", MODEL, ZED_FRONT).range_m)

    def test_ray_override(self):
        observation = observe(detection(640.0, 360.0), "zed_front", MODEL, ZED_FRONT, depth_m=5.0,
                              ray=(0.75, 0.0, 1.0))
        self.assertAlmostEqual(observation.range_m, 6.25)
        self.assertAlmostEqual(observation.starboard_m, 3.75)
        self.assertAlmostEqual(observation.ahead_m, 5.8636)

    def test_rejects_bad_depth(self):
        with self.assertRaises(ValueError):
            observe(detection(640.0, 360.0), "zed_front", MODEL, ZED_FRONT, depth_m=0.0)


class CameraModelTest(unittest.TestCase):
    def write_conf(self, folder, text=SN_CONF):
        path = Path(folder) / "SN12345.conf"
        path.write_text(text, encoding="utf-8")
        return path

    def test_reads_the_section_for_the_eye_width(self):
        with TemporaryDirectory() as folder:
            model = load_zed_conf(self.write_conf(folder), 1280, 720)
        self.assertEqual((model.fx, model.fy, model.cx, model.cy), (533.41, 533.235, 638.105, 363.2755))
        self.assertAlmostEqual(model.baseline_m, 0.119932)
        self.assertEqual(model.source, "zed_conf:SN12345.conf")
        self.assertEqual((model.width, model.height), (1280, 720))

    def test_other_widths_scale_the_nearest_larger_section(self):
        with TemporaryDirectory() as folder:
            model = load_zed_conf(self.write_conf(folder), 960, 540)  # HD (1280) scaled by 0.75
            vga_scaled = load_zed_conf(self.write_conf(folder), 640, 360)  # VGA (672) is nearest larger
        self.assertAlmostEqual(model.fx, 533.41 * 0.75)
        self.assertAlmostEqual(model.cy, 363.2755 * 0.75)
        self.assertEqual((model.width, model.height), (960, 540))
        self.assertAlmostEqual(vga_scaled.fx, 266.705 * 640 / 672)

    def test_rejects_missing_or_invalid_values(self):
        cases = [
            SN_CONF.replace("[STEREO]\nBaseline=119.932", "[STEREO]"),
            SN_CONF.replace("fx=533.41", "fx=abc"),
            SN_CONF.replace("fy=533.235\n", ""),
            SN_CONF.replace("fx=533.41", "fx=-1"),
            SN_CONF.replace("cx=638.105", "cx=nan"),
            "[MISC]\nSensor_ID=1\n",
            "not an ini file",
        ]
        with TemporaryDirectory() as folder:
            for text in cases:
                with self.subTest(text=text[:40]), self.assertRaises(ValueError):
                    load_zed_conf(self.write_conf(folder, text), 1280, 720)

    def test_ray_and_scaling(self):
        self.assertEqual(MODEL.ray(640.0, 360.0), (0.0, 0.0, 1.0))
        self.assertEqual(MODEL.ray(1140.0, 110.0), (1.0, -0.5, 1.0))
        half = MODEL.scaled(640, 360)
        self.assertEqual((half.fx, half.cx, half.cy, half.baseline_m), (250.0, 320.0, 180.0, 0.12))

    def test_nominal_zed2i(self):
        model = nominal_zed2i(1280, 720)
        self.assertEqual((model.fx, model.fy, model.cx, model.cy, model.baseline_m, model.source),
                         (527.0, 527.0, 640.0, 360.0, 0.12, "nominal"))
        self.assertAlmostEqual(nominal_zed2i(672, 376, "4mm").fx, 1055.0 * 672 / 1280)
        with self.assertRaises(ValueError):
            nominal_zed2i(1280, 720, "6mm")

    def test_nominal_from_hfov(self):
        model = nominal_from_hfov(640, 400, 90.0)
        self.assertAlmostEqual(model.fx, 320.0)
        self.assertEqual((model.fy, model.cx, model.cy, model.baseline_m), (model.fx, 320.0, 200.0, None))
        for bad in (0, 180, -5):
            with self.assertRaises(ValueError):
                nominal_from_hfov(640, 400, bad)

    def test_model_validation(self):
        with self.assertRaises(ValueError):
            CameraModel(0, 720, 500.0, 500.0, 0.0, 0.0, None, "x")
        with self.assertRaises(ValueError):
            CameraModel(1280, 720, 500.0, 500.0, 0.0, 0.0, 0.0, "x")


if __name__ == "__main__":
    unittest.main()
