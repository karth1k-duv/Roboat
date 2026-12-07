from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import signal
import tempfile
from types import SimpleNamespace as NS
import unittest
import xml.etree.ElementTree as ET

from roboat.autonomy.navigation import read_yaw
from roboat.autonomy.goto import Yaw
from roboat.core.drive_math import mix
from roboat.core.mounts import REPO_DEFAULT, load_config
from roboat.core.records import read_records
from roboat.perception.camera_model import load_zed_stereo_conf
from roboat.perception.frames import read_frame
from roboat.simulation import gazebo, gazebo_bridge as bridge
from sim.gazebo import acceptance, course


def image(data, *, width=1, height=2, step=3, encoding="bgr8"):
    return NS(data=data, width=width, height=height, step=step, encoding=encoding)


def vec(x, y, z):
    return NS(x=x, y=y, z=z)


class ImageTests(unittest.TestCase):
    def test_rgb_padding_is_removed_and_stereo_interleaves_rows(self):
        left = image(bytes([1, 2, 3, 255, 4, 5, 6, 255]), encoding="rgb8", step=4)
        right = image(bytes([10, 11, 12, 13, 14, 15]))
        pair = bridge.StereoPair()
        self.assertIsNone(pair.offer("right", 7, right))
        combined = pair.offer("left", 7, left)
        self.assertEqual(combined, bridge.BgrImage(2, 2, bytes([3, 2, 1, 10, 11, 12, 6, 5, 4, 13, 14, 15])))
        with tempfile.TemporaryDirectory() as temp:
            files = bridge.SensorFiles(temp, "revision-test")
            files.camera("zed_front", combined, 7, stereo=True)
            header, payload = read_frame(Path(temp) / "frames/zed_front.rbf")
        self.assertEqual((header["layout"], header["encoding"]), ("side_by_side", "bgr24"))
        self.assertEqual((header["revision"], header["sim_stamp_ns"], header["sequence"]), ("revision-test", 7, 1))
        self.assertEqual(payload.tobytes(), combined.pixels)

    def test_stereo_rejects_skew_duplicate_and_wrong_shape(self):
        rgb = image(bytes(6))
        pair = bridge.StereoPair()
        self.assertIsNone(pair.offer("left", 1, rgb))
        self.assertIsNone(pair.offer("right", 2, rgb))
        self.assertIsNone(pair.offer("left", 1, rgb))
        self.assertIsNotNone(pair.offer("left", 2, rgb))
        self.assertIsNone(pair.offer("left", 2, rgb))
        self.assertIsNone(pair.offer("left", 3, rgb))
        with self.assertRaises(ValueError):
            pair.offer("right", 3, image(bytes(3), height=1))

    def test_mono_alpha_and_malformed_image(self):
        self.assertEqual(bridge.image_to_bgr(image(bytes([5, 6]), step=1, encoding="mono8")).pixels,
                         bytes([5, 5, 5, 6, 6, 6]))
        self.assertEqual(bridge.image_to_bgr(image(bytes([1, 2, 3, 4]), height=1, step=4, encoding="rgba8")).pixels,
                         bytes([3, 2, 1]))
        for bad in (image(b"short"), image(bytes(6), step=2), image(bytes(6), encoding="bad")):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                bridge.image_to_bgr(bad)


class TelemetryTests(unittest.TestCase):
    def setUp(self):
        self.sample = bridge.Sample("run", "working-tree", 1, 100.0, 123)

    def test_imu_works_with_existing_reader_and_rejects_unknown_fields(self):
        imu = NS(linear_acceleration=vec(0, 0, 9.81), angular_velocity=vec(0, 0, math.pi / 2),
                 linear_acceleration_covariance=[0], angular_velocity_covariance=[0])
        snapshot = bridge.imu_snapshot(imu, self.sample, "zed_front")
        self.assertAlmostEqual(snapshot["yaw_rate_dps"], 90)
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            (directory / "zed1-imu.json").write_text(json.dumps(snapshot), encoding="utf-8")
            reading = read_yaw(directory, 100.1, preferred="zed1")
            self.assertEqual(reading, Yaw(-90.0, 100.0, "zed1"))
            self.assertIsNone(read_yaw(directory, 101.0, preferred="zed1"))
        imu.angular_velocity_covariance[0] = -1
        invalid = bridge.imu_snapshot(imu, self.sample, "zed_front")
        self.assertFalse(invalid["valid"])
        self.assertIsNone(invalid["angular_velocity_dps"])

    def test_imu_snapshot_serializes_with_ros_array_covariances(self):
        # Jazzy delivers fixed-size covariance arrays as NumPy, whose comparisons return numpy.bool_.
        # json.dumps rejects that type, so every IMU snapshot was discarded on a real ROS run.
        class Flag:
            def __init__(self, value):
                self.value = value

            def __bool__(self):
                return self.value

        class Element(float):
            def __eq__(self, other):
                return Flag(float(self) == other)

            def __ne__(self, other):
                return Flag(float(self) != other)

            __hash__ = float.__hash__

        imu = NS(linear_acceleration=vec(0, 0, 9.81), angular_velocity=vec(0, 0, 0.1),
                 linear_acceleration_covariance=[Element(0.0)] * 9, angular_velocity_covariance=[Element(0.0)] * 9)
        snapshot = bridge.imu_snapshot(imu, self.sample, "zed_front")
        self.assertIs(snapshot["valid"], True)
        json.dumps(snapshot, allow_nan=False)
        imu.angular_velocity_covariance = [Element(-1.0)] * 9
        self.assertIs(bridge.imu_snapshot(imu, self.sample, "zed_front")["valid"], False)

    def test_pose_and_gps_record_units_and_provenance(self):
        yaw = math.pi / 2
        odom = NS(pose=NS(pose=NS(position=vec(8, 3, 0.3),
                                  orientation=NS(x=0, y=0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))),
                  twist=NS(twist=NS(linear=vec(2, 0, 0))))
        pose = bridge.odometry_to_pose(odom)
        self.assertAlmostEqual(pose.heading_deg, 0)
        self.assertAlmostEqual(pose.course_over_ground_deg, 0)
        self.assertAlmostEqual(pose.ground_speed_mps, 2)
        row = bridge.pose_record(pose, self.sample)
        self.assertEqual(next(read_records([row.to_json()])).data["sim_stamp_ns"], 123)
        self.assertEqual(row.data["frame"], "gazebo_world_enu")
        gps = NS(status=NS(status=0), latitude=40.5, longitude=-85.2, altitude=3,
                 position_covariance_type=2, position_covariance=[0.25, 0, 0, 0, 0.75])
        row = bridge.gps_record(gps, self.sample, pose)
        self.assertTrue(row.valid)
        self.assertAlmostEqual(row.data["horizontal_accuracy_m"], 1)
        self.assertEqual(row.data["provenance"], "simulated")
        gps.latitude = float("nan")
        invalid = bridge.gps_record(gps, self.sample)
        self.assertFalse(invalid.valid)
        self.assertIsNone(invalid.data["latitude_deg"])
        self.assertIsNotNone(invalid.to_json())
        odom.pose.pose.orientation.w = float("nan")
        with self.assertRaises(ValueError):
            bridge.odometry_to_pose(odom)

    def test_contact_pairs_deduplicate_and_ignore_collision_order(self):
        hull, buoy = NS(name="hull", id=7), NS(name="buoy", id=13)
        message = NS(contacts=[NS(collision1=hull, collision2=buoy), NS(collision1=buoy, collision2=hull)])
        self.assertEqual(bridge.contact_pairs(message), {("buoy (13)", "hull (7)")})


class DriveTests(unittest.TestCase):
    def test_split_mixer_order_and_force_signs(self):
        drive = bridge.DrivePwm.from_pairs(mix(0, 0.6, 100), mix(0.5, 0, 100))
        self.assertEqual(drive.axes, (153, -153, 127, 127))
        self.assertEqual(drive.forces((100, 100, 255, 255)), (60, -60, 127, 127))
        for bad in (256, -300, float("nan"), float("inf"), True):
            with self.assertRaises(ValueError):
                bridge.DrivePwm(minn_left=bad)

    def test_watchdog_network_loss_and_neutral_recovery(self):
        watchdog = bridge.HostWatchdog(0.35, 0.5, 0.25, 0.05)
        limits = (255,) * 4
        thrust = bridge.DrivePwm(100, 100, 0, 0)
        neutral = bridge.DrivePwm()
        self.assertEqual(watchdog.output(0, limits), bridge.NEUTRAL)
        watchdog.odometry(1, 0)
        watchdog.accept(thrust, 100, 100, 0)
        self.assertEqual(watchdog.output(0, limits), bridge.NEUTRAL)
        watchdog.accept(neutral, 101, 101, 0)
        watchdog.accept(thrust, 102, 102, 0.01)
        self.assertEqual(watchdog.output(0.02, limits), thrust.axes)
        watchdog.odometry(2, 0.38)
        self.assertEqual(watchdog.output(0.38, limits), bridge.NEUTRAL)
        watchdog.accept(thrust, 103, 103, 0.39)
        self.assertEqual(watchdog.output(0.39, limits), bridge.NEUTRAL)
        watchdog.accept(neutral, 104, 104, 0.40)
        watchdog.accept(thrust, 105, 105, 0.41)
        watchdog.odometry(2, 0.86)  # duplicate while Gazebo is paused
        self.assertFalse(watchdog.online(0.89))
        self.assertEqual(watchdog.output(0.89, limits), bridge.NEUTRAL)

    def test_watchdog_discards_delayed_future_and_reordered_commands(self):
        watchdog = bridge.HostWatchdog(0.35, 0.5, 0.25, 0.05)
        watchdog.odometry(1, 0)
        watchdog.accept(bridge.DrivePwm(), 1_000_000_000, 1_000_000_000, 0)
        drive = bridge.DrivePwm(u92_left=100)
        for at, stamp, wall in ((0.1, 950_000_000, 1_100_000_000),
                                (0.2, 1_030_000_000, 1_300_000_000),
                                (0.3, 1_500_000_000, 1_300_000_000)):
            watchdog.accept(drive, stamp, wall, at)
            self.assertEqual(watchdog.output(at, (255,) * 4), bridge.NEUTRAL)
        self.assertTrue(bridge.echo_is_fresh("session:1000000000", "session", 1_250_000_000, 0.5))
        for echo in ("foreign:1000000000", "session:100", "session:2500000000", "session:²"):
            self.assertFalse(bridge.echo_is_fresh(echo, "session", 1_250_000_000, 0.5))

    def test_dead_client_status_expires_even_without_ros(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            (directory / "status.json").write_text(json.dumps(asdict(
                bridge.LinkStatus(True, "session", 100, 100.0, 0.5, False, "Gazebo connected"))), encoding="utf-8")
            self.assertTrue(bridge.read_link(directory, now=100.1).online)
            # A status written just after the reader took its clock is fresh (it used to read as
            # offline and disarm Gazebo missions at random); one from well in the future is not.
            self.assertTrue(bridge.read_link(directory, now=99.99).online)
            self.assertFalse(bridge.read_link(directory, now=99.9).online)
            status = bridge.read_link(directory, now=100.5)
            self.assertFalse(status.online)
            self.assertFalse(bridge.publish_drive(None, bridge.DrivePwm(), status))


class ShutdownTests(unittest.TestCase):
    def test_a_second_stop_signal_cannot_cut_the_cleanup_short(self):
        saved = {sig: signal.getsignal(sig) for sig in (signal.SIGTERM, signal.SIGINT)}
        try:
            signal.signal(signal.SIGTERM, gazebo._interrupt)
            with self.assertRaises(KeyboardInterrupt):
                gazebo._interrupt(signal.SIGTERM, None)
            self.assertIs(signal.getsignal(signal.SIGTERM), signal.SIG_IGN)
            self.assertIs(signal.getsignal(signal.SIGINT), signal.SIG_IGN)
        finally:
            for sig, handler in saved.items():
                signal.signal(sig, handler)


class CourseTests(unittest.TestCase):
    def setUp(self):
        self.course = course.load_course()
        self.vehicle = course.load_vehicle()

    def test_world_is_seeded_and_topics_match_the_bridge(self):
        layout = course.layout(self.course, 50)
        self.assertEqual(layout, course.layout(self.course, 50))
        self.assertNotEqual(layout, course.layout(self.course, 51))
        self.assertEqual([b.id for b in layout.buoys], [b.id for b in self.course.buoys])
        world = course.make_world(layout, self.vehicle, seed=50).find("world")
        self.assertEqual(world.attrib["name"], gazebo.WORLD_NAME)
        model = world.find("model[@name='roboat']")
        self.assertEqual([j.attrib["name"] for j in model.findall("joint")],
                         [f"{name}_joint" for name in bridge.THRUSTERS])
        self.assertEqual(model.findtext("link/collision/geometry/box/size"), "2.4384 1.016 0.36")
        config = gazebo.ros_bridge_config()
        incoming = {channel["gz_topic_name"] for channel in config if channel["direction"] == "GZ_TO_ROS"}
        self.assertTrue({item.text for item in model.findall("link/sensor/topic")} <= incoming)
        self.assertEqual(model.findtext("link/sensor/contact/topic"), bridge.CONTACT_TOPIC)
        self.assertEqual({channel["gz_topic_name"] for channel in config if channel["direction"] == "ROS_TO_GZ"},
                         {bridge.thrust_topic(name) for name in bridge.THRUSTERS})
        self.assertEqual(len(world.findall("model")), 2 + len(layout.buoys))
        self.assertEqual(float(world.findtext("model[@name='gate_green']/pose").split()[0]),
                         round(layout.gate[0].east_m, 11))
        self.assertEqual(world.findtext("plugin[@name='vrx::USVWind']/random_seed"), "51")

    def test_estimator_speed_lag_matches_the_hull(self):
        # The estimator predicts speed from thrust with a first-order lag. A lag far shorter than the
        # hull's made the GPS-free estimate run ahead of the boat in every speed change.
        from roboat.localization.ekf import ThrustSpeedConfig
        self.assertAlmostEqual(self.vehicle.surge_time_constant_s, 0.9176, places=3)
        self.assertAlmostEqual(ThrustSpeedConfig.load().speed_time_constant_s / self.vehicle.surge_time_constant_s,
                               1.0, delta=0.05)

    def test_hull_dynamics_match_the_mission_thrust_and_turn_models(self):
        # VRX PolyhedraBuoyancyDrag applies linear_drag * partial_mass * velocity, where partial_mass is the
        # link mass times the submerged volume fraction, and angular drag scaled by the box's mean side
        # squared. A mission predicts speed from Pilot's mixer feedback (runner.thrust_record: Minn Kota plus
        # U92 PWM per side over 255) through the thrust-speed table, and steers with the allocation's yaw
        # rate per unit turn. Drive the real mixer with all motors and check Gazebo's steady state matches
        # both, or a GPS-free mission dead-reckons the wrong distance (2026-12-07: 0.65 m/s predicted,
        # 0.32 m/s in Gazebo, estimator invalid in the slalom).
        from roboat.autonomy.allocation import allocate, default_model
        from roboat.localization.ekf import ThrustSpeedConfig
        from roboat.missions.runner import thrust_record

        v = self.vehicle
        volume = v.length_m * v.beam_m * v.hull_depth_m
        partial_mass = v.hull_mass_kg * (v.hull_mass_kg / v.fluid_density_kg_m3) / volume
        mean_side = (v.length_m + v.beam_m + v.hull_depth_m) / 3
        table, model = ThrustSpeedConfig.load(), default_model()

        def steady_state(forward, turn, power):
            pwm = allocate(forward, turn, power, motors="all")
            forces = bridge.DrivePwm.from_pairs(pwm.minn_kota, pwm.u92).forces(v.force_limits_n)
            # A thruster at +y (port) pushing forward yaws the hull clockwise (negative, REP 103).
            torque = sum(-force * offset[1] for force, offset in zip(forces, v.thruster_offsets_m))
            applied = [mk + u92 for mk, u92 in zip(pwm.minn_kota, pwm.u92)]
            fraction = thrust_record("run", "rev", 1, 0.0, applied, source="test").data["forward_fraction"]
            return (sum(forces) / (v.linear_drag * partial_mass),
                    torque / (partial_mass * v.angular_drag * mean_side ** 2), fraction)

        for power in (15, 50):
            with self.subTest(power=power):
                surge, _, fraction = steady_state(0.4, 0.0, power)
                self.assertAlmostEqual(surge / table.target_surge_mps(fraction), 1.0, delta=0.05)
        # The allocation's turn model assumes the full mixer range, which all motors reach at 50% power.
        _, yaw, _ = steady_state(0.0, 0.3, 50)
        self.assertAlmostEqual(yaw / model.velocity(0.0, 0.3).yaw_rate_radps, 1.0, delta=0.05)

    def test_link_children_have_unique_names(self):
        # libsdformat 14 (`gz sdf -k`) rejects a link whose collision, visual and sensor names repeat.
        world = course.make_world(course.layout(self.course, 3), self.vehicle, seed=3).find("world")
        for model in world.findall("model"):
            for link in model.findall("link"):
                names = [child.attrib["name"] for child in link if "name" in child.attrib]
                with self.subTest(model=model.attrib["name"], link=link.attrib["name"]):
                    self.assertEqual(len(names), len(set(names)), names)
        hull = world.find("model[@name='roboat']/link")
        self.assertEqual(hull.findtext("sensor[@name='hull_contact']/contact/collision"),
                         hull.find("collision").attrib["name"])

    def test_default_sdf_matches_generator_and_mounts(self):
        model = course.make_model(self.vehicle).find("model")
        static = ET.parse(course.ASSETS / "models" / "roboat" / "model.sdf").getroot()
        generated = course.make_model(self.vehicle)
        ET.indent(generated, space="  ")
        self.assertEqual(ET.tostring(static), ET.tostring(generated))
        self.assertIsNotNone(model.find("frame[@name='lidar_placeholder']"))
        for name, mount in load_config(REPO_DEFAULT).mounts.items():
            actual = model.findtext(f"frame[@name='{name}_mount']/pose").split()
            for want, seen in zip((*mount.position_m, *mount.rpy_rad), map(float, actual), strict=True):
                self.assertAlmostEqual(want, seen)
        with tempfile.TemporaryDirectory() as name:
            output = Path(name) / "sim.conf"
            course.write_calibration(output, self.vehicle)
            w, h = self.vehicle.camera_size_px
            calibration = load_zed_stereo_conf(output, w, h)
        self.assertAlmostEqual(calibration.left.fx, w / (2 * math.tan(math.radians(50))))
        self.assertAlmostEqual(calibration.translation_m[0], -self.vehicle.stereo_baseline_m)

    def test_validation_and_peer_configuration(self):
        with tempfile.TemporaryDirectory() as temp:
            bad = Path(temp) / "bad.json"
            values = course.load_json(course.DEFAULT_COURSE)
            values["slalom"][0]["pass_side"] = "ahead"
            bad.write_text(json.dumps(values), encoding="utf-8")
            with self.assertRaises(ValueError):
                course.load_course(bad)
            values = course.load_json(course.DEFAULT_VEHICLE)
            values["thruster_max_n"]["u92_left"] = float("nan")
            bad.write_text(json.dumps(values), encoding="utf-8")
            with self.assertRaises(ValueError):
                course.load_vehicle(bad)
        env = gazebo.peer_environment("192.0.2.7", {"ROS_DOMAIN_ID": "31", "ROS_STATIC_PEERS": "192.0.2.7;vpn"})
        self.assertEqual(env["ROS_STATIC_PEERS"], "192.0.2.7;vpn")
        self.assertEqual(env["ROS_AUTOMATIC_DISCOVERY_RANGE"], "LOCALHOST")
        with self.assertRaises(ValueError):
            gazebo.peer_environment("tcp://bad:80", {})

    def test_acceptance_needs_truth_samples_and_clearance(self):
        evidence = acceptance.Evidence(self.course, self.vehicle)
        mission = acceptance.MissionTick(outcome="passed")
        self.assertFalse(evidence.result(1, mission, (), 0).passed)
        evidence.observe(0, 7, 0, 0)
        evidence.observe(100_000_000, 8, 0, 0)
        result = evidence.result(1, mission, (), 0.2)
        self.assertTrue(result.passed)
        # Abeam the gate: half-width 2 m, minus half the 1.016 m beam and the 0.18 m buoy radius.
        self.assertAlmostEqual(result.minimum_clearance_m, 1.312)
        self.assertEqual(result.sim_seconds, 0.1)
        self.assertFalse(evidence.result(1, mission, (("roboat", "buoy"),), 1).passed)
        x, y = self.course.gate[0].east_m, self.course.gate[0].north_m
        evidence.observe(200_000_000, x, y, 0)
        self.assertLess(evidence.result(1, mission, (), 1).minimum_clearance_m, 0)
        gap = acceptance.Evidence(replace(self.course, max_pose_gap_s=0.1), self.vehicle)
        gap.observe(1, 0, 0, 0)
        gap.observe(200_000_001, 0, 0, 0)
        self.assertFalse(gap.result(1, mission, (), 1).passed)
