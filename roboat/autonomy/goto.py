"""Geographic guidance for one target. Clock, observations and output are supplied by Pilot."""

from dataclasses import dataclass
import math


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


class Guidance:
    def __init__(self, target, speed_limit=0.3, arrival_radius_m=2.0):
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
            if now - self.arrival_time >= ARRIVAL_HOLD_S:
                return self.stop("Arrived at the target.", status="arrived")
            return Command(status="holding", reason="Holding neutral at the target.")
        if self.arrival_time is not None:
            return self.stop("Boat drifted outside the arrival radius during the neutral hold.")
        if distance < self.best_distance - 0.5:
            self.best_distance = distance
            self.progress_time = now
        if now - self.progress_time >= NO_PROGRESS_S:
            return self.stop("No progress toward the target.")

        if self.acquiring is not None and not self.had_heading:
            started, origin = self.acquiring
            if now - started >= ACQUIRE_TIME_S or distance_bearing(origin, fix.position)[0] >= ACQUIRE_DISTANCE_M:
                return self.stop(f"Could not acquire a heading within {ACQUIRE_TIME_S:g} s or {ACQUIRE_DISTANCE_M:g} m.")
        if not finite(heading_deg):
            if self.had_heading:
                return self.stop("Heading estimate lost.")
            if self.acquiring is None:
                self.acquiring = now, fix.position
            # Drive straight fast enough for GPS course, but never above the blind-leg ceiling.
            self.forward = min(self.speed_limit, ACQUIRE_MAX_THRUST)
            return Command(self.forward, self.forward, "acquiring", "Moving straight to acquire GPS course.")

        self.had_heading = True
        return self.steer(bearing, heading_deg, fix.speed_mps, dt, distance=distance)

    def steer(self, bearing, heading_deg, speed_mps, dt, *, distance=None, forward_limit=None):
        """Shared heading controller for geographic targets, local targets and heading hold."""
        error = math.remainder(bearing - heading_deg, 360) / 180
        derivative = (math.remainder((error - self.last_error) * 180, 360) / 180 / dt
                      if dt and self.last_error is not None else 0)
        self.last_error = error
        self.integral = max(-0.3, min(0.3, self.integral + error * dt))
        turn = self.speed_limit * max(-1, min(1, 2.2 * error + 0.12 * self.integral + 0.15 * derivative))
        desired = self.speed_limit if forward_limit is None else forward_limit
        if distance is not None:
            desired *= min(1, max(0.3, (distance - self.arrival_radius_m) / 5))
        desired *= max(0, math.cos(math.pi * error))
        if abs(error) > 1 / 3 and speed_mps < 1:
            desired = 0
        self.forward = min(desired, self.forward + 0.4 * dt)
        left, right = self.forward + turn, self.forward - turn
        scale = max(1, abs(left) / self.speed_limit, abs(right) / self.speed_limit)
        return Command(left / scale, right / scale)
