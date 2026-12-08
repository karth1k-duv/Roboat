"""ROS-free core of the localization node: IMU and BoatMap in, LocalState fields out.

The node owns subscriptions, timers and parameters. This module owns the
conversions and the estimator, so it runs and is tested without ROS.
"""

from dataclasses import dataclass
import math

from roboat.autonomy.allocation import BodyVelocity
from roboat.core.records import Record
from roboat.localization.course_memory import CourseMemory
from roboat.localization.ekf import EkfConfig
from roboat.localization.gyro_calibration import GyroCalibrator
from roboat.localization.local_state import GYRO_MAX_AGE_S, LocalState
from roboat.ros.pilot_bridge import ROS_DRIVE_SOURCE


NANOSECONDS = 1_000_000_000
SIM_IMU_TOPIC = "/roboat/sim/zed_front/imu"
REAL_IMU_TOPIC = "/zed_front/zed_node/imu/data"


def stamp_seconds(sec, nanosec):
    if sec < 0 or not 0 <= nanosec < NANOSECONDS:
        raise ValueError("Invalid ROS stamp.")
    return sec + nanosec / NANOSECONDS


def stamp_parts(seconds):
    """Seconds to a (sec, nanosec) ROS stamp without float drift at epoch scale."""
    if not math.isfinite(seconds) or seconds < 0:
        raise ValueError("Invalid capture time.")
    numerator, denominator = seconds.as_integer_ratio()
    nanoseconds = (numerator * NANOSECONDS * 2 + denominator) // (2 * denominator)
    return divmod(nanoseconds, NANOSECONDS)


def yaw_record(*, run_id, source, sequence, capture_seconds, revision, yaw_rate_radps):
    """A ROS IMU z rate (CCW positive, body frame) as the clockwise zed_yaw record the mission reads."""
    valid = isinstance(yaw_rate_radps, (int, float)) and math.isfinite(yaw_rate_radps)
    return Record(run_id, source, sequence, capture_seconds, revision, "zed_yaw", valid,
                  {"yaw_rate_dps": -math.degrees(yaw_rate_radps) if valid else None})


def thrust_fraction(pilot, command, allocation):
    """Commanded forward fraction while Pilot reports it is applying autonomy, else neutral.

    PilotState does not yet carry applied PWM, so this is the best available feedback.
    """
    if pilot is None or command is None or not pilot.get("armed") or pilot.get("stop_latched") \
            or pilot.get("drive_source") != ROS_DRIVE_SOURCE or not command.get("valid"):
        return 0.0
    forward, _ = allocation.fractions(BodyVelocity(command["surge_mps"], command["yaw_rate_rps"]))
    return forward


@dataclass(frozen=True)
class LocalStateFields:
    valid: bool
    x_m: float
    y_m: float
    yaw_rad: float
    surge_mps: float
    gyro_bias_rps: float
    covariance: tuple[float, ...]
    capture_seconds: float


class LocalizationCore:
    """Estimator for one local frame. reset() starts a new frame, for example per mission."""

    def __init__(self, speed_table=None, *, ekf_config=None, thrust_model=None, gate_m=1.15):
        self.speed_table = speed_table
        self.ekf_config, self.thrust_model, self.gate_m = ekf_config, thrust_model, gate_m
        self.state = None
        self.memory = None
        self.frame_id = None
        self.sequence = 0
        self.calibrator = GyroCalibrator()  # Every IMU sample; quiet ones set the next frame's bias.

    def reset(self, started, frame_id):
        config = self.ekf_config or EkfConfig.load()
        self.state = LocalState(self.speed_table, started, ekf_config=config, thrust_model=self.thrust_model,
                                gyro_calibration=self.calibrator.result(started, config))
        self.memory = CourseMemory(self.gate_m)
        self.frame_id = frame_id

    def on_imu(self, *, capture_seconds, yaw_rate_radps, run_id, source, revision):
        if self.state is None or (self.state.lost and self.state.last is None):
            self.reset(capture_seconds, f"{run_id}@{capture_seconds:.3f}")
        self.sequence += 1
        record = yaw_record(run_id=run_id, source=source, sequence=self.sequence, capture_seconds=capture_seconds,
                            revision=revision, yaw_rate_radps=yaw_rate_radps)
        self.calibrator.add(record)
        return self.state.gyro(record)

    def on_map(self, record, now):
        if self.state is None or record.kind != "boat_map" or not self.state.fresh(now):
            return False
        return self.memory.observe(record, self.state, now)

    def on_thrust(self, fraction, capture_seconds):
        if fraction:
            self.calibrator.moving(capture_seconds)
        if self.state is not None:
            self.state.set_thrust(fraction, capture_seconds)

    def fields(self, now):
        """LocalState message fields, or None before the first IMU sample."""
        if self.state is None:
            return None
        estimate = self.state.estimate(now)
        if estimate is None:
            return None
        x, y, yaw, surge, bias = estimate.state
        usable = self.state.fresh(now) and estimate.valid and now - estimate.capture_seconds <= GYRO_MAX_AGE_S
        return LocalStateFields(usable, x, y, yaw, surge, bias,
                                tuple(value for row in estimate.covariance for value in row), estimate.capture_seconds)
