"""Jazzy mission node: a fixed-rate FSM timer publishing VelocityCommand and MissionStatus.

Start and stop with the std_srvs/Trigger services /roboat/mission/start and
/roboat/mission/stop. Pilot's ROS bridge decides whether a command reaches a motor.
"""

import json
import os
from pathlib import Path
from time import monotonic, time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from roboat_msgs.msg import BoatMap, MissionStatus, PilotState, VelocityCommand
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

from roboat.core.records import write_record
from roboat.missions.mission_config import CONFIG, load_course
from roboat.ros.autonomy import DEFAULT_RATE_HZ, AutonomyCore
from roboat.ros.bag_records import record_from_message
from roboat.ros.localization import (NANOSECONDS, REAL_IMU_TOPIC, SIM_IMU_TOPIC, applied_thrust, stamp_parts,
                                    stamp_seconds)
from roboat.ros.pilot_bridge import wall_stamp

LOG_INTERVAL_S = 5.0


class AutonomyNode(Node):
    def __init__(self, **kwargs):
        super().__init__("autonomy", **kwargs)
        self.use_sim = self.get_parameter("use_sim_time").value
        self.run_id = self.declare_parameter("run_id", "live").value
        self.revision = self.declare_parameter("revision", os.environ.get("ROBOAT_RELEASE") or "working-tree").value
        imu_topic = self.declare_parameter("imu_topic", SIM_IMU_TOPIC if self.use_sim else REAL_IMU_TOPIC).value
        rate_hz = self.declare_parameter("rate_hz", DEFAULT_RATE_HZ).value
        course_path = self.declare_parameter("mission_course", str(CONFIG / "autonomy-course.json")).value
        speed_path = self.declare_parameter("mission_speed_table", str(CONFIG / "autonomy-speed.json")).value
        state_dir = self.declare_parameter("state_dir", os.environ.get("STATE_DIRECTORY", "")).value
        if not 1 <= rate_hz <= 50:
            raise ValueError("rate_hz must be between 1 and 50.")
        self.evidence_dir = Path(state_dir) / "mission-evidence" if state_dir else None
        self.pending = []
        self.core = AutonomyCore(lambda: load_course(Path(course_path), Path(speed_path)), self.revision,
                                 simulated=self.use_sim, emit=self.pending.append)
        self.status_sequence = self.command_sequence = 0
        self.warned = {}
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.commands = self.create_publisher(VelocityCommand, "/roboat/cmd_vel",
                                              QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.status = self.create_publisher(MissionStatus, "/roboat/mission_status", reliable)
        self.create_subscription(Imu, imu_topic, self.on_imu,
                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(BoatMap, "/roboat/boat_map", self.on_map, reliable)
        self.create_subscription(PilotState, "/roboat/pilot_state", self.on_pilot, reliable)
        self.create_service(Trigger, "/roboat/mission/start", self.on_start)
        self.create_service(Trigger, "/roboat/mission/stop", self.on_stop)
        self.timer = self.create_timer(1.0 / rate_hz, self.on_timer)
        self.flush_timer = self.create_timer(0.5, self.flush)

    def now(self):
        return self.get_clock().now().nanoseconds / NANOSECONDS

    def warn(self, key, message):
        now = monotonic()
        if now - self.warned.get(key, -LOG_INTERVAL_S) >= LOG_INTERVAL_S:
            self.warned[key] = now
            self.get_logger().warning(message)

    def on_start(self, _request, response):
        try:
            run_id = self.core.start(self.now())
        except (OSError, RuntimeError, ValueError) as error:
            response.success, response.message = False, str(error)
        else:
            response.success, response.message = True, run_id
        return response

    def on_stop(self, _request, response):
        self.core.stop(self.now())
        response.success, response.message = True, "Stopped."
        return response

    def on_imu(self, message):
        try:
            capture = stamp_seconds(message.header.stamp.sec, message.header.stamp.nanosec)
            self.core.on_imu(capture_seconds=capture, yaw_rate_radps=message.angular_velocity.z, now=self.now())
        except ValueError as error:
            self.warn("imu", f"IMU sample ignored: {error}")

    def on_map(self, message):
        try:
            self.core.on_map(record_from_message("roboat_msgs/msg/BoatMap", message), self.now())
        except ValueError as error:
            self.warn("map", f"Boat map ignored: {error}")

    def on_pilot(self, message):
        stamp = message.header.stamp
        fields = {"armed": message.armed, "stop_latched": message.stop_latched,
                  "drive_source": message.drive_source, "reason": message.reason,
                  "capture_seconds": stamp_seconds(stamp.sec, stamp.nanosec),
                  "applied_pwm": list(message.applied_pwm),
                  "applied_capture_seconds": message.applied_capture_seconds}
        self.core.on_pilot(fields, applied_thrust(fields, self.now(), time()))

    def on_timer(self):
        now = self.now()
        velocity, status = self.core.tick(now)
        sec, nanosec = stamp_parts(now)
        run_id = status.mission_id or self.run_id
        command = VelocityCommand(run_id=run_id, source="autonomy", sequence=self.command_sequence,
                                  valid=velocity.valid, revision=self.revision,
                                  surge_mps=velocity.surge_mps, yaw_rate_rps=velocity.yaw_rate_rps)
        command.header.frame_id = "base_link"
        # Pilot checks command age against wall time, so this stamp is wall time even on sim time.
        command.header.stamp.sec, command.header.stamp.nanosec = wall_stamp()
        self.command_sequence += 1
        self.commands.publish(command)
        message = MissionStatus(run_id=run_id, source="autonomy", sequence=self.status_sequence, valid=status.valid,
                                revision=self.revision, mission_id=status.mission_id, task=status.task,
                                state=status.state, reason=status.reason, gps_free=status.gps_free)
        message.header.stamp.sec, message.header.stamp.nanosec = sec, nanosec
        self.status_sequence += 1
        self.status.publish(message)

    def flush(self):
        """Append mission evidence outside the control timer."""
        pending, self.pending[:] = list(self.pending), []
        if not pending or self.evidence_dir is None:
            return
        try:
            self.evidence_dir.mkdir(parents=True, exist_ok=True)
            for record in pending:
                with (self.evidence_dir / f"{record.run_id}.jsonl").open("a", encoding="utf-8") as stream:
                    write_record(stream, record)
        except (OSError, ValueError) as error:
            # Without evidence the run cannot be scored or replayed, so end it.
            self.core.stop(self.now(), f"Mission evidence could not be saved: {json.dumps(str(error))}")


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AutonomyNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.flush()
            node.destroy_node()
        rclpy.try_shutdown()
