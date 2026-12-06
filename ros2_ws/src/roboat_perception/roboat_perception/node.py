"""Jazzy image subscriber and reliable BoatMap publisher."""

from functools import partial
import os
from pathlib import Path
from time import monotonic_ns

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from roboat_msgs.msg import BoatMap, BuoyDetection
from sensor_msgs.msg import Image

import roboat.core.mounts
from roboat.ros.perception import (
    CameraSnapshot, MapCache, NANOSECONDS, RosFrameProcessor, SharedSettings,
    color_image, load_perception_config,
)


class PerceptionNode(Node):
    def __init__(self, **kwargs):
        super().__init__("perception", **kwargs)
        share = Path(get_package_share_directory("roboat_perception"))
        config_path = self.declare_parameter("ros_config", str(share / "config/perception-ros.json")).value
        defaults = self.declare_parameter("config_dir", str(roboat.core.mounts.REPO_DEFAULT.parent)).value
        state = self.declare_parameter("state_dir", os.environ.get("STATE_DIRECTORY", "/var/lib/roboat-gcs")).value
        self.run_id = self.declare_parameter("run_id", "live").value
        self.revision = self.declare_parameter("revision", os.environ.get("ROBOAT_RELEASE") or "working-tree").value
        if not self.run_id.strip() or not self.revision.strip():
            raise ValueError("run_id and revision are required.")
        self.use_sim = self.get_parameter("use_sim_time").value
        config = load_perception_config(Path(config_path), use_sim=self.use_sim)
        self.settings = SharedSettings(Path(defaults), Path(state), config)
        self.settings.reload()
        config = self.settings.config
        self.processor = RosFrameProcessor(config, self.settings)
        self.cache = MapCache(config)
        self.pending = {}
        self.sequence = 0
        self.error_times = {}
        self.log_interval_ns = round(config.error_log_interval_s * NANOSECONDS)
        self.output = self.create_publisher(
            BoatMap, "/roboat/boat_map", QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        sensors = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for camera in config.cameras:
            self.create_subscription(Image, camera.topic, partial(self.on_image, camera), sensors)
        # Expire observations even when /clock stops advancing.
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1.0 / config.heartbeat_hz, self.on_timer, clock=self.steady_clock)

    def warn(self, key, error):
        now = monotonic_ns()
        previous = self.error_times.get(key)
        if previous is None or now - previous >= self.log_interval_ns:
            self.get_logger().warning(f"{key}: {error}")
            self.error_times[key] = now

    def advance(self, now_ns, steady_ns):
        if now_ns < self.cache.last_clock_ns:
            self.pending.clear()
        return self.cache.advance(now_ns, steady_ns)

    def on_image(self, camera, message):
        received_ns, now_ns = monotonic_ns(), self.get_clock().now().nanoseconds
        changed = self.advance(now_ns, received_ns)
        stamp = message.header.stamp
        capture_ns = stamp.sec * NANOSECONDS + stamp.nanosec
        if 0 <= stamp.nanosec < NANOSECONDS:
            if self.cache.accepts(camera.name, capture_ns, now_ns):
                self.process_image(camera, message, capture_ns, received_ns)
                return
            if self.use_sim and 0 < capture_ns - now_ns <= self.cache.max_age_ns:
                # Image and /clock are separate streams and can arrive out of order.
                self.pending[camera] = (message, capture_ns, received_ns)
        if changed:
            self.publish(now_ns)

    def process_image(self, camera, message, capture_ns, received_ns):
        try:
            image = color_image(message.width, message.height, message.encoding, message.step, message.data)
            observations = tuple(self.processor.process(camera, image))
        except Exception as error:
            # A malformed image or optional detector failure affects only this source.
            self.cache.frames.pop(camera.name, None)
            self.warn(camera.name, error)
        else:
            self.cache.put(camera.name, CameraSnapshot(capture_ns, received_ns, observations))
        now_ns = self.get_clock().now().nanoseconds
        self.advance(now_ns, monotonic_ns())
        self.publish(now_ns)

    def on_timer(self):
        now_ns = self.get_clock().now().nanoseconds
        steady_ns = monotonic_ns()
        changed = self.advance(now_ns, steady_ns)
        try:
            if self.settings.reload():
                config = self.settings.config
                self.processor = RosFrameProcessor(config, self.settings)
                self.cache.reconfigure(config)
                self.pending.clear()
                self.timer.timer_period_ns = round(NANOSECONDS / config.heartbeat_hz)
                changed = True
        except (OSError, ValueError) as error:
            self.warn("settings reload", error)
        if changed or not self.cache.frames:
            self.publish(now_ns)
        for camera, (message, capture_ns, received_ns) in list(self.pending.items()):
            now_ns, steady_ns = self.get_clock().now().nanoseconds, monotonic_ns()
            if self.advance(now_ns, steady_ns):
                self.publish(now_ns)
            if camera not in self.pending:
                break
            expired = steady_ns - received_ns > self.cache.max_age_ns
            if expired or capture_ns <= now_ns:
                del self.pending[camera]
                if not expired and self.cache.accepts(camera.name, capture_ns, now_ns):
                    self.process_image(camera, message, capture_ns, received_ns)

    def publish(self, now_ns):
        capture_ns, valid, objects = self.cache.snapshot(now_ns)
        message = BoatMap(
            run_id=self.run_id, source="perception", sequence=self.sequence,
            valid=valid, revision=self.revision,
            buoys=[BuoyDetection(**{key: value for key, value in obj.items() if key != "kind"})
                   for obj in objects],
        )
        self.sequence += 1
        message.header.frame_id = "base_link"
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(capture_ns, NANOSECONDS)
        self.output.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PerceptionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
