"""ROS graph and launch smoke checks for a sourced Jazzy overlay."""

import importlib.util
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from time import monotonic
import unittest


ROOT = Path(__file__).resolve().parents[1]
LAUNCH = ROOT / "ros2_ws/src/roboat_bringup/launch"
ROS_RUNTIME = all(importlib.util.find_spec(name) for name in ("rclpy", "launch_ros", "roboat_msgs", "roboat_perception"))
PIXEL_RUNTIME = all(importlib.util.find_spec(name) for name in ("numpy", "cv2"))


def load_launch(filename):
    spec = importlib.util.spec_from_file_location("test_launch", LAUNCH / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@unittest.skipUnless(ROS_RUNTIME, "requires Jazzy with the Roboat overlay")
class LaunchTest(unittest.TestCase):
    def test_default_sim_launch_has_no_optional_drivers_and_rejects_mixed_mode(self):
        from launch import LaunchContext
        from launch.actions import DeclareLaunchArgument
        from launch_ros.actions import Node

        module = load_launch("bringup.launch.py")
        context = LaunchContext()
        for action in module.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        actions = module._actions(context)
        self.assertEqual(len(actions), 1)
        self.assertIsInstance(actions[0], Node)
        context.launch_configurations["enable_oak"] = "true"
        with self.assertRaisesRegex(RuntimeError, "use_sim"):
            module._actions(context)

    def test_bag_launch_rejects_invalid_topics(self):
        from launch import LaunchContext
        from launch.actions import DeclareLaunchArgument, ExecuteProcess

        module = load_launch("record.launch.py")
        context = LaunchContext()
        context.launch_configurations["output"] = "/tmp/roboat-test"
        for action in module.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        self.assertIsInstance(module._actions(context)[0], ExecuteProcess)
        context.launch_configurations["extra_topics"] = "--all"
        with self.assertRaisesRegex(RuntimeError, "absolute ROS topic"):
            module._actions(context)


@unittest.skipUnless(ROS_RUNTIME and PIXEL_RUNTIME, "requires Jazzy, Roboat overlay, NumPy and OpenCV")
class NodeTest(unittest.TestCase):
    def test_best_effort_color_image_yields_reliable_map_then_expires(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.parameter import Parameter
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from roboat_msgs.msg import BoatMap
        from roboat_perception.node import PerceptionNode
        from sensor_msgs.msg import Image

        with TemporaryDirectory() as folder:
            defaults = Path(folder)
            shutil.copy(ROOT / "config/sensor-mounts.json", defaults)
            # Synthetic target's known height enables size ranging in the real detector pipeline.
            defaults_data = json.loads((ROOT / "config/buoy-colors.json").read_text(encoding="utf-8"))
            defaults_data["classes"][0]["height_m"] = 0.5
            (Path(folder) / "buoy-colors.json").write_text(json.dumps(defaults_data), encoding="utf-8")
            context = Context()
            rclpy.init(context=context)
            self.addCleanup(context.try_shutdown)
            node = PerceptionNode(context=context, parameter_overrides=[
                Parameter("config_dir", value=str(defaults)),
                Parameter("state_dir", value=folder),
                Parameter("run_id", value="ros-smoke"),
            ])
            self.addCleanup(node.destroy_node)
            test_node = rclpy.create_node("perception_smoke_input", context=context)
            self.addCleanup(test_node.destroy_node)
            executor = SingleThreadedExecutor(context=context)
            self.addCleanup(executor.shutdown)
            executor.add_node(node)
            executor.add_node(test_node)
            publisher = test_node.create_publisher(
                Image, "/zed_front/zed_node/rgb/color/rect/image",
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
            maps = []
            test_node.create_subscription(
                BoatMap, "/roboat/boat_map", maps.append,
                QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
            )
            pixels = bytearray(64 * 48 * 3)
            for y in range(16, 31):
                for x in range(24, 39):
                    pixels[(y * 64 + x) * 3 + 2] = 255
            image = Image(width=64, height=48, step=192, encoding="bgr8", data=pixels)
            deadline = monotonic() + 6
            while monotonic() < deadline and not any(item.valid and item.buoys for item in maps):
                image.header.stamp = test_node.get_clock().now().to_msg()
                publisher.publish(image)
                executor.spin_once(timeout_sec=0.025)
            valid = next((item for item in maps if item.valid and item.buoys), None)
            self.assertIsNotNone(valid)
            self.assertEqual((valid.run_id, valid.header.frame_id, valid.buoys[0].color),
                             ("ros-smoke", "base_link", "red"))
            deadline = monotonic() + 3
            while monotonic() < deadline and maps[-1].valid:
                executor.spin_once(timeout_sec=0.05)
            self.assertGreater(maps[-1].sequence, valid.sequence)
            self.assertFalse(maps[-1].valid)
            self.assertEqual(len(maps[-1].buoys), 0)
