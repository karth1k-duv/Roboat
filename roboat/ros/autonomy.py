"""ROS-free core of the autonomy node: the GPS-free mission on a fixed-rate tick.

The node subscribes to IMU, BoatMap and PilotState, calls tick() from a timer,
and publishes the returned VelocityCommand and MissionStatus fields. Pilot stays
the only motor gateway: a command here is a request it may ignore.
"""

from dataclasses import dataclass
import math
import secrets

from roboat.core.records import Record
from roboat.localization.gyro_calibration import GyroCalibrator
from roboat.missions.runner import ENVIRONMENT, Mission
from roboat.ros.localization import APPLIED_MAX_AGE_S, thrust_fraction, yaw_record


DEFAULT_RATE_HZ = 10.0


@dataclass(frozen=True)
class VelocityFields:
    valid: bool
    surge_mps: float
    yaw_rate_rps: float


@dataclass(frozen=True)
class StatusFields:
    valid: bool
    mission_id: str
    task: str
    state: str
    reason: str
    gps_free: bool


NEUTRAL = VelocityFields(False, 0.0, 0.0)


class AutonomyCore:
    """Owns at most one Mission. All methods take the node's clock in seconds."""

    def __init__(self, load_course, revision, *, simulated, tuning=ENVIRONMENT, emit=None):
        self.load_course = load_course
        self.revision = revision
        self.simulated = simulated
        self.tuning = tuning
        self.emit = emit
        self.mission = None
        self.pilot = None
        self.last_command = None
        self.imu_sequence = 0
        self.thrust_sequence = 0
        self.calibrator = GyroCalibrator()  # Every IMU sample; quiet ones set the next mission's bias.
        self.calibration_sequence = 0
        self.applied = None  # (fraction, capture, pwm) Pilot last reported applying.
        self.applied_used = None  # Capture of the applied thrust the mission last ingested.

    @property
    def active(self):
        return self.mission is not None and self.mission.active

    def start(self, now, run_id=None):
        if self.active:
            raise RuntimeError("A mission is already running.")
        course = self.load_course()
        run_id = run_id or "ros-mission-" + secrets.token_hex(8)
        self.mission = Mission(course, run_id, self.revision, now, simulated=self.simulated, emit=self.emit,
                               tuning=self.tuning, gyro_calibrator=self.calibrator)
        self.last_command = None
        self.imu_sequence = 0
        return run_id

    def stop(self, now, reason="Stopped from ROS."):
        if self.mission is not None:
            self.mission.stop(now, reason, operator=True)

    def on_pilot(self, fields, applied=None):
        """PilotState as a dict. Loss of the lease or a STOP ends the mission.

        applied: (forward fraction, capture on this clock) from localization.applied_thrust, when fresh.
        """
        self.pilot = dict(fields)
        if applied is not None:
            fraction, capture = applied
            if any(fields.get("applied_pwm") or ()):
                self.calibrator.moving(capture)
            if self.applied is None or capture > self.applied[1]:
                self.applied = (fraction, capture, tuple(fields.get("applied_pwm") or ()))
        if self.active and (not fields.get("armed") or fields.get("stop_latched")):
            self.mission.stop(fields.get("capture_seconds", self.mission.last_tick),
                              fields.get("reason") or "Pilot is disarmed or stopped.", operator=True)

    def on_imu(self, *, capture_seconds, yaw_rate_radps, now, source="ros-imu"):
        self.calibration_sequence += 1
        self.calibrator.add(yaw_record(run_id="autonomy-imu", source=source, sequence=self.calibration_sequence,
                                       capture_seconds=capture_seconds, revision=self.revision,
                                       yaw_rate_radps=yaw_rate_radps))
        if not self.active:
            return
        self.imu_sequence += 1
        self.mission.ingest(yaw_record(run_id=self.mission.run_id + ":imu", source=source,
                                       sequence=self.imu_sequence, capture_seconds=capture_seconds,
                                       revision=self.revision, yaw_rate_radps=yaw_rate_radps), now)

    def on_map(self, record, now):
        if self.active and record.kind == "boat_map":
            self.mission.ingest(record, now)

    def tick(self, now):
        """One fixed-rate step. Never blocks. Returns (VelocityFields, StatusFields)."""
        mission = self.mission
        if mission is None:
            return NEUTRAL, StatusFields(True, "", "", "idle", "", True)
        command = mission.step(now) if mission.active else None
        if command is not None and mission.active and command.status == "driving" \
                and command.surge_mps is not None and math.isfinite(command.surge_mps):
            velocity = VelocityFields(True, command.surge_mps, command.yaw_rate_radps)
        else:
            velocity = NEUTRAL
        if velocity.valid and (velocity.surge_mps or velocity.yaw_rate_rps):
            self.calibrator.moving(now)
        if command is not None:
            mission.record_command(now, command, {"ros_cmd_vel": [velocity.surge_mps, velocity.yaw_rate_rps]})
        self.last_command = {"valid": velocity.valid, "surge_mps": velocity.surge_mps,
                             "yaw_rate_rps": velocity.yaw_rate_rps}
        if mission.active:
            applied = self.applied
            if applied is not None and 0 <= now - applied[1] <= APPLIED_MAX_AGE_S:
                if applied[1] != self.applied_used and applied[1] >= mission.started:
                    self.applied_used = applied[1]
                    self.thrust_sequence += 1
                    mission.ingest(self._thrust(applied[1], applied[0], applied[2], source="pilot-applied"), now)
            else:
                self.thrust_sequence += 1
                forward = thrust_fraction(self.pilot, self.last_command, mission.allocation)
                mission.ingest(self._thrust(now, forward), now)
        snapshot = mission.status_snapshot()
        reason = snapshot["reason"] or snapshot["command_reason"] or ""
        state = snapshot["command_status"] if mission.active else snapshot["status"]
        return velocity, StatusFields(True, mission.run_id, snapshot["task"] or "", state, reason, True)

    def _thrust(self, capture, forward, pwm=None, *, source="autonomy-command"):
        return Record(self.mission.run_id, source, self.thrust_sequence, capture, self.revision,
                      "pilot_thrust", True, {"forward_fraction": forward, "applied_pwm": list(pwm) if pwm else None})
