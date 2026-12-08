"""Jazzy EKF node: IMU and BoatMap in, roboat_msgs/LocalState out at a fixed rate."""

import os
from time import monotonic, time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from roboat_msgs.msg import BoatMap, LocalState, MissionStatus, PilotState, VelocityCommand
from sensor_msgs.msg import Imu

from roboat.autonomy.allocation import default_model
from roboat.missions.mission_config import load_course
from roboat.missions.tuning import MissionTuning
from roboat.ros.bag_records import record_from_message
from roboat.ros.localization import (
    NANOSECONDS, REAL_IMU_TOPIC, SIM_IMU_TOPIC, LocalizationCore, applied_thrust, stamp_parts, stamp_seconds,
    thrust_fraction,
)

LOG_INTERVAL_S = 5.0


class LocalizationNode(Node):
    def __init__(self, **kwargs):
        super().__init__("localization", **kwargs)
        self.use_sim = self.get_parameter("use_sim_time").value
        self.run_id = self.declare_parameter("run_id", "live").value
        self.revision = self.declare_parameter("revision", os.environ.get("ROBOAT_RELEASE") or "working-tree").value
        imu_topic = self.declare_parameter("imu_topic", SIM_IMU_TOPIC if self.use_sim else REAL_IMU_TOPIC).value
        rate_hz = self.declare_parameter("rate_hz", 20.0).value
        if not 1 <= rate_hz <= 100:
            raise ValueError("rate_hz must be between 1 and 100.")
        course = load_course()
        tuning = MissionTuning.from_environment()
        self.allocation = default_model()
        self.core = LocalizationCore(course.speed, ekf_config=tuning.ekf_config(), thrust_model=course.thrust,
                                     gate_m=course.raw["association_gate_m"])
        self.mission_id = None
        self.pilot = None
        self.command = None
        self.sequence = 0
        self.warned = {}
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        sensors = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.output = self.create_publisher(LocalState, "/roboat/local_state", reliable)
        self.create_subscription(Imu, imu_topic, self.on_imu, sensors)
        self.create_subscription(BoatMap, "/roboat/boat_map", self.on_map, reliable)
        self.create_subscription(MissionStatus, "/roboat/mission_status", self.on_mission, reliable)
        self.create_subscription(PilotState, "/roboat/pilot_state", self.on_pilot, reliable)
        self.create_subscription(VelocityCommand, "/roboat/cmd_vel", self.on_command,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.timer = self.create_timer(1.0 / rate_hz, self.on_timer)

    def now(self):
        return self.get_clock().now().nanoseconds / NANOSECONDS

    def warn(self, key, message):
        now = monotonic()
        if now - self.warned.get(key, -LOG_INTERVAL_S) >= LOG_INTERVAL_S:
            self.warned[key] = now
            self.get_logger().warning(message)

    def on_imu(self, message):
        try:
            capture = stamp_seconds(message.header.stamp.sec, message.header.stamp.nanosec)
            if not self.core.on_imu(capture_seconds=capture, yaw_rate_radps=message.angular_velocity.z,
                                    run_id=self.run_id, source="imu", revision=self.revision):
                self.warn("imu", "IMU sample rejected; the local estimate needs a new frame.")
        except ValueError as error:
            self.warn("imu", f"IMU sample ignored: {error}")

    def on_map(self, message):
        try:
            self.core.on_map(record_from_message("roboat_msgs/msg/BoatMap", message), self.now())
        except ValueError as error:
            self.warn("map", f"Boat map ignored: {error}")

    def on_mission(self, message):
        # A new mission starts a new local frame so this estimate matches the mission's.
        if message.mission_id and message.mission_id != self.mission_id and message.state not in ("idle", ""):
            self.mission_id = message.mission_id
            stamp = message.header.stamp
            self.core.reset(stamp_seconds(stamp.sec, stamp.nanosec), message.mission_id)

    def on_pilot(self, message):
        self.pilot = {"armed": message.armed, "stop_latched": message.stop_latched,
                      "drive_source": message.drive_source, "applied_pwm": list(message.applied_pwm),
                      "applied_capture_seconds": message.applied_capture_seconds}
        applied = applied_thrust(self.pilot, self.now(), time())
        if applied is not None:
            self.core.on_applied(*applied)

    def on_command(self, message):
        self.command = {"valid": message.valid, "surge_mps": message.surge_mps,
                        "yaw_rate_rps": message.yaw_rate_rps}
        self.core.on_commanded(thrust_fraction(self.pilot, self.command, self.allocation),
                               stamp_seconds(message.header.stamp.sec, message.header.stamp.nanosec))

    def on_timer(self):
        now = self.now()
        fields = self.core.fields(now)
        if fields is None:
            return
        message = LocalState(run_id=self.run_id, source="local_ekf", sequence=self.sequence, valid=fields.valid,
                             revision=self.revision, x_m=fields.x_m, y_m=fields.y_m, yaw_rad=fields.yaw_rad,
                             surge_mps=fields.surge_mps, gyro_bias_rps=fields.gyro_bias_rps,
                             covariance=list(fields.covariance))
        self.sequence += 1
        message.header.frame_id = "start_pose"
        message.header.stamp.sec, message.header.stamp.nanosec = stamp_parts(fields.capture_seconds)
        self.output.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LocalizationNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
