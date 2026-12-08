"""GPS-free local state in the frame of the boat at mission start, estimated by LocalEKF.

The mission frame is unchanged: x is right of the start heading, y is along it,
and heading is clockwise degrees. The EKF uses REP 103 (X forward, Y left,
yaw counterclockwise), so this adapter converts at the boundary.

Every distinct gyro sample advances the filter at its own capture epoch. Late
measurements (boat maps are stamped with their oldest camera frame) rewind to the
checkpoint before their capture time and replay the retained gyro samples, so
corrections are fused at the time they were observed.
"""

from bisect import bisect_left, bisect_right, insort
from collections import deque
from dataclasses import dataclass
import logging
import math

from roboat.autonomy.goto import finite
from roboat.localization.ekf import LocalEKF
from roboat.localization.pose import wrap_angle


LOG = logging.getLogger(__name__)
GYRO_MAX_AGE_S = 0.25
MAX_GYRO_GAP_S = 0.15
MAP_MAX_AGE_S = 0.5
REWIND_WINDOW_S = 1.0
CLOCK_SLEW_S = 0.05
DEDUP_KEYS = 4096


def vector(heading):
    angle = math.radians(heading)
    return math.sin(angle), math.cos(angle)


def world_offset(starboard, ahead, heading):
    sin_h, cos_h = vector(heading)
    return starboard * cos_h + ahead * sin_h, -starboard * sin_h + ahead * cos_h


def ekf_point(xy):
    """Mission (right, forward) to EKF (forward, left)."""
    return float(xy[1]), -float(xy[0])


@dataclass(frozen=True)
class LocalPose:
    x: float = 0.0  # Right of the start heading.
    y: float = 0.0  # Along the start heading.
    heading_deg: float = 0.0

    @property
    def xy(self):
        return self.x, self.y

    def project(self, starboard, ahead):
        dx, dy = world_offset(starboard, ahead, self.heading_deg)
        return self.x + dx, self.y + dy

    @classmethod
    def from_state(cls, state):
        return cls(-state[1], state[0], math.degrees(-state[2]) % 360)


@dataclass(frozen=True)
class SpeedTable:
    version: int
    calibration: str
    points: tuple

    def speed(self, thrust):
        magnitude = min(1, abs(thrust))
        for (a, low), (b, high) in zip(self.points, self.points[1:]):
            if magnitude <= b:
                return math.copysign(low + (high - low) * (magnitude - a) / (b - a), thrust)
        raise ValueError("Speed table must cover full thrust.")


@dataclass(frozen=True)
class EstimatorLimits:
    """Mission limits on the EKF's reported 1-sigma uncertainty."""

    hold_position_sigma_m: float = 2.0
    hold_heading_sigma_rad: float = 0.5


@dataclass(frozen=True)
class EstimatorStatus:
    fresh: bool  # Gyro input is current and the filter is running.
    valid: bool  # The EKF's own validity (freshness, correction age and uncertainty).
    hold: bool  # Do not move: inputs are stale or uncertainty exceeds the hold limits.
    slow: bool  # Move at reduced thrust: the EKF reports invalid but within hold limits.
    position_sigma_m: float | None = None
    heading_sigma_rad: float | None = None
    reason: str | None = None


class LocalState:
    """Single-writer estimator adapter. Feed records in arrival order with one capture clock."""

    def __init__(self, speed_table, started, *, ekf_config=None, thrust_model=None, limits=None,
                 gyro_calibration=None):
        """gyro_calibration: a GyroCalibration from the quiet gyro before started, applied when the
        first sample comes from the same gyro source."""
        self.speed_table = speed_table
        self.started = started
        self.ekf = LocalEKF(ekf_config, thrust_model)
        self.gyro_calibration = gyro_calibration
        self.calibrated = False
        self.limits = EstimatorLimits() if limits is None else limits
        self.last = None
        self.identity = None
        self.mag_zero = None
        self.mag_capture = None
        self.lost = False
        self.failure = None
        self.stats = {"buoy_updates": 0, "buoy_rejected": 0, "heading_updates": 0, "heading_rejected": 0,
                      "late": 0, "duplicates": 0, "rewinds": 0}
        self._epoch = None
        self._previous_rate = None
        self._gyro_epochs, self._gyro_rates = [], []
        self._checkpoint_epochs, self._checkpoints = [], []
        self._base = None
        self._measurements = []  # [epoch, order, kind, payload, accepted], sorted by (epoch, order)
        self._pending = []
        self._order = 0
        self._thrust_epochs, self._thrust_values = [-math.inf], [0.0]
        self._dedup, self._dedup_order = set(), deque()
        self._pose_state = None
        self._pose = LocalPose()

    # Public pose and speed, in the mission frame.

    @property
    def pose(self):
        state = self.ekf.state
        if state is not self._pose_state:
            self._pose_state, self._pose = state, LocalPose.from_state(state)
        return self._pose

    @property
    def speed_mps(self):
        return self.ekf.state[3]

    @property
    def thrust(self):
        return self._thrust_values[-1]

    @thrust.setter
    def thrust(self, value):
        self.set_thrust(value)

    def set_thrust(self, value, capture=None):
        """Record applied signed thrust in [-1, 1] from its capture time onward."""
        value = max(-1.0, min(1.0, float(value)))
        if capture is None:
            capture = -math.inf if self._epoch is None else self._epoch
        index = bisect_right(self._thrust_epochs, capture)
        if index > 0 and self._thrust_values[index - 1] == value and index == len(self._thrust_epochs):
            return
        self._thrust_epochs.insert(index, capture)
        self._thrust_values.insert(index, value)
        # Intervals that started after this capture used the previous thrust.
        if self._epoch is not None and capture < self._epoch and not self.lost:
            self._rewind(capture, inclusive=True)

    def _thrust_at(self, epoch):
        return self._thrust_values[bisect_right(self._thrust_epochs, epoch) - 1]

    # Validity.

    def fresh(self, now):
        return (not self.lost and self.last is not None and self.last.valid
                and 0 <= now - self.last.capture_seconds <= GYRO_MAX_AGE_S)

    def status(self, now):
        if not self.fresh(now):
            reason = self.failure or "Gyro input is stale or was interrupted."
            return EstimatorStatus(False, False, True, False, reason=reason)
        estimate = self.ekf.estimate(max(now, self.ekf.capture_seconds))
        limits = self.limits
        hold = (estimate.position_sigma_m > limits.hold_position_sigma_m
                or estimate.heading_sigma_rad > limits.hold_heading_sigma_rad)
        reason = ("Local estimate uncertainty is above the hold limit." if hold
                  else None if estimate.valid else "Local estimate is degraded; slowing.")
        return EstimatorStatus(True, estimate.valid, hold, not hold and not estimate.valid,
                               estimate.position_sigma_m, estimate.heading_sigma_rad, reason)

    def valid(self, now):
        """True when the pose may drive the boat (possibly slowly; see status())."""
        return not self.status(now).hold

    def estimate(self, now):
        if self.ekf.capture_seconds is None:
            return None
        return self.ekf.estimate(max(now, self.ekf.capture_seconds))

    # Inputs.

    def gyro(self, sample):
        identity = (sample.run_id, sample.source, sample.revision)
        capture = sample.capture_seconds
        if capture < self.started or self.lost:
            return False
        if self.identity is not None and identity != self.identity:
            return self._lose("The gyro stream changed during the mission.")
        if self.last is not None and sample.sequence <= self.last.sequence:
            return False
        if self.last is None and capture - self.started > GYRO_MAX_AGE_S:
            return self._lose("The first gyro sample arrived too late.")
        rate = sample.data.get("yaw_rate_dps")
        device_time = sample.data.get("device_seconds", capture)
        if not sample.valid or not finite(rate) or abs(rate) > 360 or not finite(device_time):
            return self._lose("Invalid gyro sample.")
        rate_radps = -math.radians(rate)  # Records are clockwise-positive; the EKF is CCW.

        if self.last is None:
            epoch = capture
            calibration = self.gyro_calibration
            self.calibrated = bool(calibration and calibration.accepted and calibration.stream
                                   and calibration.stream[1] == sample.source)
            if self.calibrated:
                self.ekf.initialize(epoch, gyro_yaw_bias_radps=calibration.bias_radps,
                                    gyro_bias_sigma_radps=calibration.sigma_radps)
            else:
                self.ekf.initialize(epoch)
            snapshot = self.ekf.snapshot()
            self._base = (epoch, snapshot)
            self._checkpoint_epochs, self._checkpoints = [epoch], [snapshot]
            self._previous_rate = rate_radps
        else:
            elapsed = device_time - self.last.data.get("device_seconds", self.last.capture_seconds)
            if sample.sequence != self.last.sequence + 1:
                return self._lose(f"A gyro interval is missing: sample {sample.sequence} followed "
                                  f"{self.last.sequence}.")
            if not 0 < elapsed <= MAX_GYRO_GAP_S:
                return self._lose(f"A gyro interval is missing: {elapsed:.3f} s between device samples.")
            if capture < self.last.capture_seconds:
                return self._lose("A gyro interval is missing: capture time went backwards "
                                  f"{self.last.capture_seconds - capture:.3f} s.")
            # Integrate on the device clock; keep it within CLOCK_SLEW_S of host capture time.
            epoch = capture if "device_seconds" not in sample.data else self._epoch + elapsed
            if abs(epoch - capture) > CLOCK_SLEW_S:
                epoch = max(capture, self._epoch + 1e-6)
            interval_rate = 0.5 * (rate_radps + self._previous_rate)
            self._previous_rate = rate_radps
            self._gyro_epochs.append(epoch)
            self._gyro_rates.append(interval_rate)
            due = sorted((item for item in self._pending if item[0] <= epoch), key=lambda m: (m[0], m[1]))
            if due:
                self._pending = [item for item in self._pending if item[0] > epoch]
                for item in due:
                    insort(self._measurements, item, key=lambda m: (m[0], m[1]))
            try:
                self._run(((epoch, interval_rate),), due)
            except (ArithmeticError, ValueError) as error:
                return self._lose(f"Local estimator failed: {error}")
            self._prune(epoch)
        self._epoch = epoch
        self.last = sample
        self.identity = identity
        return True

    def magnetometer(self, heading_deg, capture):
        """Correct heading from a calibrated compass, relative to its value at launch."""
        if (not finite(heading_deg) or self.last is None or capture < self.started or self.lost
                or (self.mag_capture is not None and capture <= self.mag_capture)):
            return False
        pose = self.pose_at(capture)
        if pose is None:
            return False
        if self.mag_zero is None:
            if capture - self.started > GYRO_MAX_AGE_S:
                return False
            self.mag_zero = heading_deg - pose.heading_deg
        self.mag_capture = capture
        relative = heading_deg - self.mag_zero
        return self._measure(capture, "heading", wrap_angle(-math.radians(relative)))

    def observe_buoy(self, capture, starboard_m, ahead_m, landmark_xy, *, key=None, landmark_sigma_m=0.0):
        """Fuse a re-observed, established buoy. key deduplicates republished detections."""
        if key is not None:
            if key in self._dedup:
                self.stats["duplicates"] += 1
                return False
            self._dedup.add(key)
            self._dedup_order.append(key)
            if len(self._dedup_order) > DEDUP_KEYS:
                self._dedup.discard(self._dedup_order.popleft())
        if not all(finite(value) for value in (starboard_m, ahead_m, landmark_sigma_m, *landmark_xy)):
            return False
        return self._measure(capture, "buoy", (float(starboard_m), float(ahead_m), ekf_point(landmark_xy),
                                               max(0.0, float(landmark_sigma_m))))

    def pose_at(self, capture):
        epochs = self._checkpoint_epochs
        if not epochs or capture < epochs[0]:
            return None
        if capture >= epochs[-1]:
            return self.pose if capture <= epochs[-1] + GYRO_MAX_AGE_S else None
        index = bisect_right(epochs, capture)
        a, b = epochs[index - 1], epochs[index]
        first, second = self._checkpoints[index - 1][4], self._checkpoints[index][4]
        f = (capture - a) / (b - a)
        heading = first[2] + f * wrap_angle(second[2] - first[2])
        return LocalPose.from_state((first[0] + f * (second[0] - first[0]),
                                     first[1] + f * (second[1] - first[1]), heading))

    # Internals.

    def _lose(self, reason):
        self.lost = True
        self.failure = reason
        LOG.warning("Local estimator invalid: %s", reason)
        return False

    def _measure(self, capture, kind, payload):
        if self.lost or self._epoch is None or not finite(capture):
            return False
        self._order += 1
        item = [capture, self._order, kind, payload, None]
        if capture > self._epoch:
            if capture > self._epoch + GYRO_MAX_AGE_S:
                return False
            self._pending.append(item)
            return True
        insort(self._measurements, item, key=lambda m: (m[0], m[1]))
        if not self._rewind(capture, inclusive=False):
            self._measurements.remove(item)
            self.stats["late"] += 1
            return False
        return bool(item[4])

    def _rewind(self, capture, *, inclusive):
        """Restore the newest checkpoint before capture and replay later inputs."""
        epochs = self._checkpoint_epochs
        index = bisect_left(epochs, capture) - 1 if not inclusive else bisect_right(epochs, capture) - 1
        base = self._base
        if index >= 0:
            start, snapshot = epochs[index], self._checkpoints[index]
            include_start = False
        elif base is not None and capture >= base[0]:
            (start, snapshot), index, include_start = base, -1, True
        else:
            return False
        self.stats["rewinds"] += 1
        try:
            self.ekf.restore(snapshot)
            del self._checkpoint_epochs[index + 1:], self._checkpoints[index + 1:]
            if index < 0:
                self._checkpoint_epochs.append(start)
                self._checkpoints.append(snapshot)
            first = bisect_right(self._gyro_epochs, start)
            gyro = tuple(zip(self._gyro_epochs[first:], self._gyro_rates[first:]))
            measurements = [item for item in self._measurements
                            if item[0] > start or (include_start and item[0] == start)]
            if include_start:
                self._apply_at(start, measurements)
            self._run(gyro, [item for item in measurements if item[0] > start])
        except (ArithmeticError, ValueError) as error:
            self._lose(f"Local estimator failed: {error}")
            return False
        return True

    def _apply_at(self, epoch, measurements):
        for item in measurements:
            if item[0] == epoch:
                self._update(item)
        if measurements and self._checkpoint_epochs and self._checkpoint_epochs[-1] == epoch:
            self._checkpoints[-1] = self.ekf.snapshot()

    def _run(self, gyro, measurements):
        index = 0
        for epoch, rate in gyro:
            while index < len(measurements) and measurements[index][0] < epoch:
                item = measurements[index]
                if item[0] > self.ekf.capture_seconds:
                    self._predict_to(item[0], rate)
                self._update(item)
                index += 1
            self._predict_to(epoch, rate)
            while index < len(measurements) and measurements[index][0] == epoch:
                self._update(measurements[index])
                index += 1
            self._checkpoint_epochs.append(epoch)
            self._checkpoints.append(self.ekf.snapshot())

    def _predict_to(self, epoch, rate):
        current = self.ekf.capture_seconds
        if epoch > current:
            self.ekf.predict(epoch, rate, self._thrust_at(current))

    def _update(self, item):
        epoch, _, kind, payload, _ = item
        if kind == "buoy":
            starboard, ahead, landmark, sigma = payload
            accepted = self.ekf.update_buoy(epoch, starboard_m=starboard, ahead_m=ahead, landmark_m=landmark,
                                            landmark_sigma_m=sigma)
        else:
            accepted = self.ekf.update_heading(epoch, payload)
        if item[4] is None:
            self.stats[f"{kind}_{'updates' if accepted else 'rejected'}"] += 1
        item[4] = accepted

    def _prune(self, epoch):
        cutoff = epoch - REWIND_WINDOW_S
        epochs = self._checkpoint_epochs
        drop = bisect_left(epochs, cutoff) - 1
        if drop >= 64:
            del epochs[:drop], self._checkpoints[:drop]
            self._base = None
            start = epochs[0]
            first = bisect_right(self._gyro_epochs, start)
            del self._gyro_epochs[:first], self._gyro_rates[:first]
            self._measurements = [item for item in self._measurements if item[0] > start]
            keep = max(0, bisect_right(self._thrust_epochs, start) - 1)
            del self._thrust_epochs[:keep], self._thrust_values[:keep]
