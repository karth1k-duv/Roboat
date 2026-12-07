"""Local-frame targets and passage checks for Phase 3 and Return."""

from dataclasses import dataclass
import math

from roboat.localization.local_state import vector

# A slalom target needs this many sightings, so a few false detections cannot become one.
SLALOM_TARGET_SIGHTINGS = 5
# Later slalom buoys must sit within this distance of the line through the previous one.
SLALOM_LINE_TOLERANCE_M = 2.5


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def shift(point, direction, metres):
    return point[0] + metres * direction[0], point[1] + metres * direction[1]


def project(point, origin, direction):
    return (point[0] - origin[0]) * direction[0] + (point[1] - origin[1]) * direction[1]


def segment_distance(point, start, end):
    """Distance from a point to the segment from start to end."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    length2 = dx * dx + dy * dy
    share = 0.0 if not length2 else max(0.0, min(1.0, ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy)
                                                  / length2))
    return distance(point, (start[0] + share * dx, start[1] + share * dy))


def hull_radius(pose, direction, course):
    forward = vector(pose.heading_deg)
    right = forward[1], -forward[0]
    return (course.length / 2 * abs(project(forward, (0, 0), direction))
            + course.beam / 2 * abs(project(right, (0, 0), direction)))


@dataclass(frozen=True)
class Demand:
    target: tuple | None = None
    heading_deg: float | None = None
    complete: bool = False
    error: str | None = None
    slow: bool = False


class Gate:
    def __init__(self, task, course):
        self.task, self.course = task, course
        self.geometry = None
        self.aligned = False
        self.entered = False
        self.crossed = False

    def acquire(self, memory, pose, now):
        candidates = []
        for port in memory.seen(self.task["colors"][0], now):
            for starboard in memory.seen(self.task["colors"][1], now):
                width = distance(port.xy, starboard.xy)
                minimum, maximum = self.task["width_m"]
                if not minimum <= width <= maximum:
                    continue
                tangent = ((starboard.x - port.x) / width, (starboard.y - port.y) / width)
                normal = -tangent[1], tangent[0]
                midpoint = ((port.x + starboard.x) / 2, (port.y + starboard.y) / 2)
                if project(pose.xy, midpoint, normal) < -self.course.length / 2:
                    options = (midpoint, tangent, normal, width)
                    candidates.append((distance(pose.xy, midpoint), port.id, starboard.id, options))
        if candidates:
            self.geometry = min(candidates)[-1]
        return self.geometry is not None

    def step(self, pose):
        center, tangent, normal, width = self.geometry
        along = project(pose.xy, center, normal)
        across = project(pose.xy, center, tangent)
        half_depth = hull_radius(pose, normal, self.course)
        if not self.aligned:
            staging = shift(center, normal, -(self.course.length + 0.25))
            if distance(pose.xy, staging) > 0.40 and along < -(self.course.length + 0.25):
                return Demand(target=staging, slow=True)
            self.aligned = True
        if along < -half_depth:
            self.entered = True
        elif not self.entered:
            return Demand(error="Gate entry could not be verified.")
        close = self.course.raw["buoy_radius_m"] + self.task["clearance_m"]
        if abs(along) <= half_depth + close:
            side = hull_radius(pose, tangent, self.course)
            if abs(across) + side + close >= width / 2:
                return Demand(error="Gate aperture cannot clear the hull.")
        if along >= 0:
            self.crossed = True
        target = center if along < -0.65 else shift(center, normal, self.task["exit_m"])
        if self.crossed and along >= self.task["exit_m"] - 0.32 and along > half_depth + close:
            return Demand(complete=True)
        return Demand(target=target)


class Slalom:
    def __init__(self, task, course):
        self.task, self.course = task, course
        self.forward = vector(task["heading_deg"])
        self.right = self.forward[1], -self.forward[0]
        self.last_station = None
        self.last_target = None
        self.passed = []
        self.index = 0
        self.target = None
        self.approached = False
        self.crossed = False

    def acquire(self, memory, pose, now):
        candidates = []
        for buoy in memory.seen(self.task["color"], now):
            station = project(buoy.xy, (0, 0), self.forward)
            if (buoy.sightings >= SLALOM_TARGET_SIGHTINGS and project(buoy.xy, pose.xy, self.forward) > 1.5
                    and (self.last_station is None or station >= self.last_station + self.task["min_spacing_m"])
                    and (self.last_target is None
                         or abs(project(buoy.xy, self.last_target, self.right)) <= SLALOM_LINE_TOLERANCE_M)):
                candidates.append((station, buoy.id, buoy.xy))
        if candidates:
            self.target = min(candidates)[-1]
        return self.target is not None

    def step(self, pose):
        side_sign = 1 if self.task["sides"][self.index] == "starboard" else -1
        close = self.course.raw["buoy_radius_m"] + self.task["clearance_m"]
        lane = self.course.beam / 2 + close + 0.50
        length = self.course.length
        line = shift(self.target, self.right, side_sign * lane)
        along = project(pose.xy, self.target, self.forward)
        across = side_sign * project(pose.xy, self.target, self.right)
        half_depth = hull_radius(pose, self.forward, self.course)
        if abs(along) <= half_depth + self.course.raw["buoy_radius_m"]:
            if across < hull_radius(pose, self.right, self.course) + close:
                return Demand(error="Slalom side or hull clearance could not be verified.")
        start = shift(line, self.forward, -(length / 2 + 0.65))
        finish = shift(line, self.forward, length / 2 + close + 0.6)
        if not self.approached:
            if distance(pose.xy, start) > 0.36:
                return Demand(target=start, slow=True)
            self.approached = True
        if along >= 0:
            self.crossed = True
        if self.crossed and along >= length / 2 + close + 0.32:
            self.last_station = project(self.target, (0, 0), self.forward)
            self.last_target = self.target
            self.passed.append(self.target)
            self.index += 1
            self.target = None
            self.approached = self.crossed = False
            return Demand(complete=self.index == len(self.task["sides"]))
        return Demand(target=finish, slow=True)


class Return:
    """Waypoints back to the dock.

    With a configured lane and at least two passed slalom buoys, the route runs beside the mapped
    slalom line: past the last buoy, then abeam of the dock, then the dock. Fixed dock-frame waypoints
    follow the start heading instead, so a start a few degrees off the course line turns them toward
    the last slalom buoy (3 of 300 seeded runs touched it).
    """

    def __init__(self, task, memory, slalom=()):
        self.dock_radius = task["dock_radius_m"]
        self.dock = memory.dock
        lane = task.get("lane")
        if lane and len(slalom) >= 2 and distance(slalom[0], slalom[-1]) > 1.0:
            first, last = slalom[0], slalom[-1]
            length = distance(first, last)
            forward = (last[0] - first[0]) / length, (last[1] - first[1]) / length
            right = forward[1], -forward[0]
            offset = lane["offset_m"] * (1 if lane["side"] == "starboard" else -1)
            entry = shift(shift(last, forward, lane["beyond_m"]), right, offset)
            abeam = shift(shift(last, forward, project(self.dock, last, forward)), right, offset)
            points = [entry, abeam]
        else:
            points = [tuple(point) for point in task["waypoints_m"]]
        self.route = [*points, self.dock]
        self.index = 0

    @property
    def target(self):
        return self.route[self.index]

    def step(self, pose):
        last = self.index == len(self.route) - 1
        if distance(pose.xy, self.target) <= (self.dock_radius if last else 0.70):
            if last:
                return Demand(complete=True)
            self.index += 1
            last = self.index == len(self.route) - 1
        return Demand(target=self.target, slow=last)


class Search:
    def __init__(self, origin, heading, spacing):
        self.target = origin
        self.heading = heading
        self.spacing = spacing
        self.leg = 0

    def step(self, pose):
        if distance(pose.xy, self.target) <= 0.55:
            self.target = shift(self.target, vector(self.heading + 90 * (self.leg % 4)),
                                self.spacing * (1 + self.leg // 2))
            self.leg += 1
        return Demand(target=self.target, slow=True)
