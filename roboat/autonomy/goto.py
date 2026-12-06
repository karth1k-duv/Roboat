"""Geographic guidance for one target. Clock, observations and output are supplied by Pilot."""

from dataclasses import dataclass, fields
import json
import math
from pathlib import Path

from roboat.autonomy.allocation import AllocationModel, default_model


EARTH_RADIUS_M = 6371008.8
MAX_FIX_AGE_S = 1.0
MAX_ACCURACY_M = 5.0
GST_RECENT_S = 10.0
ACQUIRE_TIME_S = 15.0
ACQUIRE_DISTANCE_M = 10.0
COURSE_MIN_SPEED_MPS = 0.3
FORWARD_CONFIRMATION_S = 2.0
# Without a heading the boat drives straight blind, so cap that leg below the run's speed limit.
ACQUIRE_MAX_THRUST = 0.4
NO_PROGRESS_S = 25.0
ARRIVAL_HOLD_S = 0.5


def finite(value):
    return type(value) is int or (type(value) is float and math.isfinite(value))


@dataclass(frozen=True)
class Point:
    lat: float
    lon: float

    @property
    def valid(self):
        return (finite(self.lat) and abs(self.lat) <= 90
                and finite(self.lon) and abs(self.lon) <= 180)


def offset(origin, point):
    east = math.remainder(point.lon - origin.lon, 360) * math.cos(math.radians((origin.lat + point.lat) / 2))
    return tuple(EARTH_RADIUS_M * math.radians(axis) for axis in (east, point.lat - origin.lat))


def distance_bearing(origin, target):
    east, north = offset(origin, target)
    return math.hypot(east, north), math.degrees(math.atan2(east, north)) % 360


def inside_polygon(point, polygon):
    """Ray casting in local coordinates. A point on an edge counts as inside."""
    origin = polygon[0]
    x, y = offset(origin, point)
    vertices = [offset(origin, vertex) for vertex in polygon]
    inside = False
    for (ax, ay), (bx, by) in zip(vertices, vertices[1:] + vertices[:1]):
        if (min(ax, bx) - 1e-6 <= x <= max(ax, bx) + 1e-6
                and min(ay, by) - 1e-6 <= y <= max(ay, by) + 1e-6
                and abs((bx - ax) * (y - ay) - (by - ay) * (x - ax)) <= 1e-6):
            return True
        if (ay > y) != (by > y) and x < ax + (bx - ax) * (y - ay) / (by - ay):
            inside = not inside
    return inside


@dataclass(frozen=True)
class Fix:
    position: Point
    capture: float
    accuracy_m: float | None
    speed_mps: float | None
    course_deg: float | None = None
    valid: bool = True
    accuracy_estimated: bool = False
    gst_received_seconds: float | None = None
    accuracy_from_gst: bool = False
    epoch: float | None = None


def fix_problem(fix, now, *, require_recent_gst=False):
    if fix is None or not fix.valid or not fix.position.valid:
        return "No valid GPS fix."
    if not finite(fix.capture) or not now - MAX_FIX_AGE_S < fix.capture <= now:
        return "GPS fix is stale or its timestamp is invalid."
    if (require_recent_gst and finite(fix.gst_received_seconds)
            and now - GST_RECENT_S <= fix.gst_received_seconds <= now
            and not fix.accuracy_from_gst):
        return "Waiting for receiver-reported GST accuracy for the GPS fix."
    if not finite(fix.accuracy_m) or not 0 <= fix.accuracy_m < MAX_ACCURACY_M:
        return "GPS horizontal accuracy must be under 5 m."
    if not finite(fix.speed_mps) or fix.speed_mps < 0:
        return "GPS ground speed is unavailable."
    return None


@dataclass(frozen=True)
class Yaw:
    rate_dps: float  # Positive clockwise, like GPS bearing.
    capture: float
    source: str


class HeadingEstimate:
    def __init__(self, *, use_magnetometer=False):
        self.use_magnetometer = use_magnetometer
        self.heading = None
        self.last_time = None
        self.last_course = None
        self.course_heading = None
        self.yaw_source = None

    def update(self, now, fix, yaw=None, magnetometer_deg=None, *, forward_confirmed=False):
        dt = 0 if self.last_time is None else now - self.last_time
        self.last_time = now
        epoch = fix.epoch if finite(fix.epoch) else fix.capture
        course_valid = (forward_confirmed and finite(fix.speed_mps) and fix.speed_mps > COURSE_MIN_SPEED_MPS
                        and finite(fix.course_deg) and 0 <= fix.course_deg <= 360)
        if course_valid and (self.last_course is None or epoch > self.last_course):
            self.heading = fix.course_deg % 360
            self.last_course = epoch
            self.course_heading = self.heading
            self.yaw_source = None
            return self.heading, "GPS course"
        if (self.heading is not None and 0 <= dt <= 0.3 and yaw is not None
                and finite(yaw.rate_dps) and abs(yaw.rate_dps) <= 360
                and finite(yaw.capture) and now - 0.3 < yaw.capture <= now
                and self.yaw_source in (None, yaw.source)):
            self.heading = (self.heading + yaw.rate_dps * dt) % 360
            self.yaw_source = yaw.source
            return self.heading, yaw.source
        if self.use_magnetometer and finite(magnetometer_deg):
            self.heading = magnetometer_deg % 360
            self.yaw_source = None
            return self.heading, "magnetometer"
        if course_valid and epoch == self.last_course and self.yaw_source is None:
            self.heading = self.course_heading
            return self.heading, "GPS course"
        self.heading = None
        return None, None


@dataclass(frozen=True)
class Command:
    left: float = 0.0  # Signed fraction of Pilot's per-motor ceiling.
    right: float = 0.0
    status: str = "driving"
    reason: str | None = None
    # The planner's body-velocity request behind left/right (REP 103: yaw CCW positive).
    surge_mps: float | None = None
    yaw_rate_radps: float | None = None


GUIDANCE_CONFIG = Path(__file__).resolve().parents[2] / "config" / "guidance.json"
GAIN_LIMITS = {
    "heading_kp": (0, 20), "heading_ki": (0, 5), "heading_kd": (0, 5), "integral_limit": (0, 1),
    "derivative_filter_s": (0, 2), "forward_ramp_per_s": (0.01, 5), "turn_in_place_error_deg": (5, 180),
    "turn_in_place_speed_mps": (0, 5), "slowdown_distance_m": (0.1, 50), "min_slowdown_fraction": (0, 1),
    "acquire_max_thrust": (0.05, 1), "acquire_time_s": (1, 120), "acquire_distance_m": (1, 100),
    "no_progress_s": (1, 300), "arrival_hold_s": (0, 10), "yaw_rate_per_turn_radps": (0.05, 10),
    "forward_deadband": (0, 0.49), "turn_deadband": (0, 0.49),
}


@dataclass(frozen=True)
class GuidanceGains:
    """Heading controller and Go-to-point tunables. Defaults match config/guidance.json."""

    heading_kp: float = 2.2
    heading_ki: float = 0.12
    heading_kd: float = 0.15
    integral_limit: float = 0.3
    derivative_filter_s: float = 0.1
    forward_ramp_per_s: float = 0.4
    turn_in_place_error_deg: float = 60.0
    turn_in_place_speed_mps: float = 1.0
    slowdown_distance_m: float = 5.0
    min_slowdown_fraction: float = 0.3
    acquire_max_thrust: float = ACQUIRE_MAX_THRUST
    acquire_time_s: float = ACQUIRE_TIME_S
    acquire_distance_m: float = ACQUIRE_DISTANCE_M
    no_progress_s: float = NO_PROGRESS_S
    arrival_hold_s: float = ARRIVAL_HOLD_S
    yaw_rate_per_turn_radps: float = 1.6
    forward_deadband: float = 0.0
    turn_deadband: float = 0.0

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            low, high = GAIN_LIMITS[field.name]
            if not finite(value) or not low <= value <= high:
                raise ValueError(f"Guidance {field.name} must be between {low} and {high}.")

    @classmethod
    def from_mapping(cls, data):
        names = {field.name for field in fields(cls)}
        values = {key: value for key, value in data.items() if key not in ("version", "note")}
        if values.keys() != names:
            raise ValueError(f"Guidance settings differ from schema: {', '.join(sorted(values.keys() ^ names))}.")
        return cls(**values)

    @classmethod
    def load(cls, path=GUIDANCE_CONFIG):
        with Path(path).open(encoding="utf-8") as stream:
            data = json.load(stream)
        if not isinstance(data, dict) or type(data.get("version")) is not int or data["version"] != 1:
            raise ValueError(f"{path} must be a version 1 guidance config.")
        return cls.from_mapping(data)

    def allocation(self, thrust=None):
        return AllocationModel(thrust or default_model().thrust, self.yaw_rate_per_turn_radps,
                               self.forward_deadband, self.turn_deadband)


DEFAULT_GAINS = GuidanceGains()


class Guidance:
    def __init__(self, target, speed_limit=0.3, arrival_radius_m=2.0, *, gains=None, allocation=None):
        self.gains = DEFAULT_GAINS if gains is None else gains
        self.allocation = self.gains.allocation() if allocation is None else allocation
        self.filtered_error = None
        self.target = target
        self.speed_limit = speed_limit
        self.arrival_radius_m = arrival_radius_m
        self.last_time = None
        self.progress_time = None
        self.best_distance = math.inf
        self.acquiring = None
        self.had_heading = False
        self.arrival_time = None
        self.forward = 0.0
        self.integral = 0.0
        self.last_error = None
        self.terminal = None

    def stop(self, reason, *, status="stopped"):
        self.terminal = Command(status=status, reason=reason)
        return self.terminal

    def step(self, now, fix, heading_deg, *, fix_time=None):
        if self.terminal is not None:
            return self.terminal
        if reason := fix_problem(fix, now if fix_time is None else fix_time):
            return self.stop(reason)
        distance, bearing = distance_bearing(fix.position, self.target)
        dt = 0 if self.last_time is None else min(0.25, max(0, now - self.last_time))
        self.last_time = now
        if distance <= self.arrival_radius_m:
            if self.arrival_time is None:
                self.arrival_time = now
            if now - self.arrival_time >= self.gains.arrival_hold_s:
                return self.stop("Arrived at the target.", status="arrived")
            return Command(status="holding", reason="Holding neutral at the target.")
        if self.arrival_time is not None:
            return self.stop("Boat drifted outside the arrival radius during the neutral hold.")
        if distance < self.best_distance - 0.5:
            self.best_distance = distance
            self.progress_time = now
        if now - self.progress_time >= self.gains.no_progress_s:
            return self.stop("No progress toward the target.")

        if self.acquiring is not None and not self.had_heading:
            started, origin = self.acquiring
            gains = self.gains
            if (now - started >= gains.acquire_time_s
                    or distance_bearing(origin, fix.position)[0] >= gains.acquire_distance_m):
                return self.stop(f"Could not acquire a heading within {gains.acquire_time_s:g} s "
                                 f"or {gains.acquire_distance_m:g} m.")
        if not finite(heading_deg):
            if self.had_heading:
                return self.stop("Heading estimate lost.")
            if self.acquiring is None:
                self.acquiring = now, fix.position
            # Drive straight fast enough for GPS course, but never above the blind-leg ceiling.
            self.forward = min(self.speed_limit, self.gains.acquire_max_thrust)
            return Command(self.forward, self.forward, "acquiring", "Moving straight to acquire GPS course.")

        self.had_heading = True
        return self.steer(bearing, heading_deg, fix.speed_mps, dt, distance=distance)

    def reset_rates(self):
        """Forget derivative history, for example after a hold."""
        self.last_error = None
        self.filtered_error = None

    def request(self, bearing, heading_deg, speed_mps, dt, *, distance=None, forward_limit=None):
        """Heading controller. Bearing and heading are clockwise degrees; returns a BodyVelocity."""
        gains = self.gains
        error = math.remainder(bearing - heading_deg, 360) / 180
        # Low-pass the error before differentiating so gyro and wave noise do not reach the D term.
        if self.filtered_error is None:
            filtered = error
        else:
            alpha = 1.0 if not dt else dt / (gains.derivative_filter_s + dt)
            filtered = self.filtered_error + alpha * math.remainder((error - self.filtered_error) * 180, 360) / 180
        derivative = (math.remainder((filtered - self.last_error) * 180, 360) / 180 / dt
                      if dt and self.last_error is not None else 0)
        self.filtered_error = self.last_error = filtered
        self.integral = max(-gains.integral_limit, min(gains.integral_limit, self.integral + error * dt))
        turn = self.speed_limit * max(-1, min(1, gains.heading_kp * error + gains.heading_ki * self.integral
                                               + gains.heading_kd * derivative))
        desired = self.speed_limit if forward_limit is None else forward_limit
        if distance is not None:
            desired *= min(1, max(gains.min_slowdown_fraction,
                                  (distance - self.arrival_radius_m) / gains.slowdown_distance_m))
        desired *= max(0, math.cos(math.pi * error))
        if abs(error) > gains.turn_in_place_error_deg / 180 and speed_mps < gains.turn_in_place_speed_mps:
            desired = 0
        self.forward = min(desired, self.forward + gains.forward_ramp_per_s * dt)
        return self.allocation.velocity(self.forward, turn)

    def command(self, velocity):
        """Allocate a body-velocity request to left/right fractions within the speed limit."""
        forward, turn = self.allocation.fractions(velocity)
        left, right = forward + turn, forward - turn
        scale = max(1, abs(left) / self.speed_limit, abs(right) / self.speed_limit)
        return Command(left / scale, right / scale, surge_mps=velocity.surge_mps,
                       yaw_rate_radps=velocity.yaw_rate_radps)

    def steer(self, bearing, heading_deg, speed_mps, dt, *, distance=None, forward_limit=None):
        """Shared heading controller for geographic targets, local targets and heading hold."""
        return self.command(self.request(bearing, heading_deg, speed_mps, dt, distance=distance,
                                         forward_limit=forward_limit))
