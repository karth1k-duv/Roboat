"""GPS-free dead reckoning in the frame of the boat at mission start."""

from collections import deque
from dataclasses import dataclass
import math

from roboat.autonomy.goto import finite


GYRO_MAX_AGE_S = 0.25
MAX_GYRO_GAP_S = 0.15
MAP_MAX_AGE_S = 0.5


def vector(heading):
    angle = math.radians(heading)
    return math.sin(angle), math.cos(angle)


def world_offset(starboard, ahead, heading):
    sin_h, cos_h = vector(heading)
    return starboard * cos_h + ahead * sin_h, -starboard * sin_h + ahead * cos_h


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


class LocalState:
    """Consume each distinct gyro sample and hold when an interval cannot be reconstructed."""

    def __init__(self, speed_table, started):
        self.speed_table = speed_table
        self.started = started
        self.pose = LocalPose()
        self.history = deque()
        self.last = None
        self.identity = None
        self.mag_zero = None
        self.mag_capture = None
        self.lost = False
        self.thrust = 0.0
        self.speed_mps = 0.0

    def valid(self, now):
        return (not self.lost and self.last is not None and self.last.valid
                and 0 <= now - self.last.capture_seconds <= GYRO_MAX_AGE_S)

    def gyro(self, sample):
        identity = (sample.run_id, sample.source, sample.revision)
        capture = sample.capture_seconds
        if capture < self.started or self.lost:
            return False
        if self.identity is not None and identity != self.identity:
            self.lost = True
            return False
        if self.last is not None and sample.sequence <= self.last.sequence:
            return False
        if self.last is None and capture - self.started > GYRO_MAX_AGE_S:
            self.lost = True
            return False
        rate = sample.data.get("yaw_rate_dps")
        device_time = sample.data.get("device_seconds", capture)
        if not sample.valid or not finite(rate) or abs(rate) > 360 or not finite(device_time):
            self.lost = True
            return False

        if self.last is not None:
            elapsed = device_time - self.last.data.get("device_seconds", self.last.capture_seconds)
            if (not 0 < elapsed <= MAX_GYRO_GAP_S or capture < self.last.capture_seconds
                    or sample.sequence != self.last.sequence + 1):
                self.lost = True
                return False
            turn = (rate + self.last.data["yaw_rate_dps"]) * elapsed / 2
            self.speed_mps = self.speed_table.speed(self.thrust)
            dx, dy = world_offset(0, self.speed_mps * elapsed, self.pose.heading_deg + turn / 2)
            self.pose = LocalPose(self.pose.x + dx, self.pose.y + dy, (self.pose.heading_deg + turn) % 360)
        self.last = sample
        self.identity = identity
        self.history.append((capture, self.pose))
        while self.history[0][0] < capture - 1.0:
            self.history.popleft()
        return True

    def magnetometer(self, heading_deg, capture):
        if (not finite(heading_deg) or self.last is None or capture < self.started
                or (self.mag_capture is not None and capture <= self.mag_capture)):
            return False
        pose = self.pose_at(capture)
        if pose is None:
            return False
        if self.mag_zero is None:
            if capture - self.started > GYRO_MAX_AGE_S:
                return False
            self.mag_zero = heading_deg - pose.heading_deg
        error = math.remainder(heading_deg - self.mag_zero - pose.heading_deg, 360)
        if abs(error) > 25:
            return False
        self.mag_capture = capture
        self.pose = LocalPose(*self.pose.xy, (self.pose.heading_deg + 0.025 * error) % 360)
        self.history[-1] = self.history[-1][0], self.pose
        return True

    def pose_at(self, capture):
        if not self.history or capture < self.history[0][0]:
            return None
        for (a, first), (b, second) in zip(self.history, list(self.history)[1:]):
            if capture <= b and b > a:
                f = (capture - a) / (b - a)
                return LocalPose(first.x + f * (second.x - first.x),
                                 first.y + f * (second.y - first.y),
                                 (first.heading_deg + f * math.remainder(second.heading_deg - first.heading_deg, 360)) % 360)
        if capture <= self.history[-1][0] + GYRO_MAX_AGE_S:
            return self.pose
        return None

    def correct(self, dx, dy):
        def shifted(pose):
            return LocalPose(pose.x + dx, pose.y + dy, pose.heading_deg)

        self.pose = shifted(self.pose)
        self.history = deque((time, shifted(pose)) for time, pose in self.history)
