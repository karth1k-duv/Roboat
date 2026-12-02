"""Runtime ROS test executed only in the Jazzy CI container."""

import time

import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Illuminance
from std_msgs.msg import String

from roboat.core.records import Record
from roboat.simulation.ros_replay import PREFIX, make_publisher


def main():
    rclpy.init(args=[])
    node = rclpy.create_node("roboat_replay_smoke")
    try:
        publish = make_publisher(node)
        poses, lux, records = [], [], []
        topics = ((PoseStamped, "/pose", poses), (Illuminance, "/illuminance", lux),
                  (String, "/record", records))
        subscriptions = [node.create_subscription(kind, PREFIX + topic, target.append, 10)
                         for kind, topic, target in topics]
        pose = Record("run", "course", 1, 0, "test", "course_tick", True,
                      {"x": 2, "y": 3, "heading": 0, "pose_valid": True})
        light = Record("run", "esp32", 1, 0, "test", "illuminance", True, {"lux": 225})
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and not all(target for _, _, target in topics):
            publish(pose)
            publish(light)
            for _ in subscriptions:
                rclpy.spin_once(node, timeout_sec=0.15)
        assert poses and lux and records, "Expected pose, illuminance, and record topics"
        assert (poses[0].pose.position.x, poses[0].pose.position.y) == (3, -2)
        assert lux[0].illuminance == 225
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
