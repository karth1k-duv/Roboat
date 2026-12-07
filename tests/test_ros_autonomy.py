"""ROS-free cores of the localization and autonomy nodes, plus guarded node checks."""

import ast
import importlib.util
import math
from pathlib import Path
import unittest

from roboat.autonomy.allocation import default_model
from roboat.core.records import Record
from roboat.missions.mission_config import load_course
from roboat.ros.autonomy import NEUTRAL, AutonomyCore
from roboat.ros.localization import LocalizationCore, stamp_parts, stamp_seconds, thrust_fraction, yaw_record
from roboat.ros.pilot_bridge import ROS_DRIVE_SOURCE


ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "ros2_ws/src"
ROS_RUNTIME = all(importlib.util.find_spec(name) for name in ("rclpy", "roboat_msgs", "std_srvs"))


def boat_map(sequence, now, *positions, valid=True):
    objects = [{"kind": "buoy", "color": color, "starboard_m": x, "ahead_m": y, "range_source": "stereo"}
               for color, x, y in positions]
    return Record("ros", "perception", sequence, now, "test", "boat_map", valid, {"objects": objects})


GATE = (("green", -2, 8), ("red", 2, 8))


class AdapterTests(unittest.TestCase):
    def test_imu_rate_and_stamps_convert_to_mission_conventions(self):
        record = yaw_record(run_id="r", source="imu", sequence=1, capture_seconds=2.5, revision="t",
                            yaw_rate_radps=0.1)
        self.assertAlmostEqual(record.data["yaw_rate_dps"], -math.degrees(0.1))  # CCW ROS to clockwise records.
        self.assertFalse(yaw_record(run_id="r", source="imu", sequence=2, capture_seconds=2.6, revision="t",
                                    yaw_rate_radps=float("nan")).valid)
        sec, nanosec = stamp_parts(1_800_000_000.123456789)
        self.assertEqual(sec, 1_800_000_000)
        self.assertLessEqual(abs(nanosec - 123456789), 240)  # The float's own resolution at epoch scale.
        self.assertEqual(stamp_seconds(*stamp_parts(12.5)), 12.5)
        with self.assertRaises(ValueError):
            stamp_seconds(1, 2_000_000_000)

    def test_thrust_feedback_only_while_pilot_applies_autonomy(self):
        command = {"valid": True, "surge_mps": 0.9, "yaw_rate_rps": 0.0}
        model = default_model()
        applying = {"armed": True, "stop_latched": False, "drive_source": ROS_DRIVE_SOURCE}
        self.assertAlmostEqual(thrust_fraction(applying, command, model), 0.5)
        for pilot in (None, {**applying, "armed": False}, {**applying, "stop_latched": True},
                      {**applying, "drive_source": "manual"}):
            self.assertEqual(thrust_fraction(pilot, command, model), 0.0)
        self.assertEqual(thrust_fraction(applying, {**command, "valid": False}, model), 0.0)

    def test_localization_core_publishes_a_valid_estimate_with_covariance(self):
        core = LocalizationCore()
        self.assertIsNone(core.fields(0))
        for i in range(41):
            now = 10 + i / 40
            core.on_imu(capture_seconds=now, yaw_rate_radps=0.0, run_id="live", source="imu", revision="t")
            if i % 4 == 0:
                core.on_map(boat_map(i, now, *GATE), now)
        fields = core.fields(11.0)
        self.assertTrue(fields.valid)
        self.assertEqual(len(fields.covariance), 25)
        self.assertEqual(fields.capture_seconds, 11.0)
        self.assertGreater(core.state.stats["buoy_updates"], 0)
        self.assertFalse(core.fields(11.5).valid)  # Gyro went stale.
        core.reset(20, "mission-2")
        self.assertIsNone(core.fields(20))


class AutonomyCoreTests(unittest.TestCase):
    def setUp(self):
        self.core = AutonomyCore(load_course, "test", simulated=True, tuning=None)
        self.pilot = {"armed": True, "stop_latched": False, "drive_source": ROS_DRIVE_SOURCE, "capture_seconds": 0}

    def feed(self, start, ticks, *, imu=True, maps=True):
        results = []
        for i in range(ticks):
            now = start + i / 10
            if imu:
                for k in range(1, 5):
                    self.core.on_imu(capture_seconds=now - 0.1 + k * 0.025, yaw_rate_radps=0.0, now=now)
            if maps:
                self.core.on_map(boat_map(i, now, *GATE), now)
            results.append(self.core.tick(now))
        return results

    def test_idle_then_fixed_rate_commands_and_status(self):
        velocity, status = self.core.tick(0)
        self.assertEqual((velocity, status.state), (NEUTRAL, "idle"))
        self.core.on_pilot(self.pilot)
        run_id = self.core.start(100.0, "ros-test")
        self.assertEqual(run_id, "ros-test")
        with self.assertRaises(RuntimeError):
            self.core.start(100.0)
        self.core.on_imu(capture_seconds=100.0, yaw_rate_radps=0.0, now=100.0)
        results = self.feed(100.1, 30)
        driving = [velocity for velocity, status in results if velocity.valid]
        self.assertTrue(driving)
        self.assertTrue(all(velocity.surge_mps >= 0 and math.isfinite(velocity.yaw_rate_rps)
                            for velocity in driving))
        status = results[-1][1]
        self.assertEqual((status.mission_id, status.task, status.gps_free), ("ros-test", "gate", True))
        thrust = [r for r in self.core.mission.records if r.kind == "mission_command"]
        self.assertEqual(thrust[-1].data["outputs"]["ros_cmd_vel"][0], results[-1][0].surge_mps)

    def test_stale_perception_neutral_and_pilot_stop_ends_the_mission(self):
        self.core.on_pilot(self.pilot)
        self.core.start(100.0, "ros-stop")
        self.core.on_imu(capture_seconds=100.0, yaw_rate_radps=0.0, now=100.0)
        self.feed(100.1, 5)
        held = self.feed(100.6, 8, maps=False)
        self.assertEqual(held[-1][0], NEUTRAL)
        self.assertEqual(held[-1][1].state, "holding")
        self.core.on_pilot({**self.pilot, "armed": False, "reason": "Lease lost.", "capture_seconds": 101.5})
        velocity, status = self.core.tick(101.6)
        self.assertEqual((velocity, status.state, status.reason), (NEUTRAL, "stopped", "Lease lost."))


class PackageTests(unittest.TestCase):
    def test_packages_declare_the_executables_bringup_launches(self):
        launch = (SRC / "roboat_bringup/launch/bringup.launch.py").read_text(encoding="utf-8")
        for component in ("localization", "autonomy"):
            package = SRC / f"roboat_{component}"
            setup = (package / "setup.py").read_text(encoding="utf-8")
            self.assertIn(f'"{component} = roboat_{component}.node:main"', setup)
            self.assertTrue((package / "resource" / f"roboat_{component}").is_file())
            self.assertIn(f"<name>roboat_{component}</name>", (package / "package.xml").read_text(encoding="utf-8"))
            ast.parse((package / f"roboat_{component}/node.py").read_text(encoding="utf-8"))
        self.assertIn('Node(package=f"roboat_{component}", executable=component', launch)

    def test_algorithms_stay_free_of_ros_imports(self):
        # Module-level imports only: the Gazebo bridge imports rclpy lazily inside its runner.
        for path in (ROOT / "roboat").rglob("*.py"):
            body = ast.parse(path.read_text(encoding="utf-8")).body
            modules = {alias.name for node in body if isinstance(node, ast.Import) for alias in node.names}
            modules |= {node.module for node in body if isinstance(node, ast.ImportFrom) and node.module}
            self.assertFalse({name for name in modules if name.split(".")[0] in ("rclpy", "roboat_msgs")},
                             path)


@unittest.skipUnless(ROS_RUNTIME, "requires Jazzy with the Roboat overlay")
class NodeImportTests(unittest.TestCase):
    def test_nodes_import(self):
        import roboat_autonomy.node  # noqa: F401
        import roboat_localization.node  # noqa: F401


if __name__ == "__main__":
    unittest.main()
