"""Local-frame targets and passage checks for Phase 3 and Return."""

from dataclasses import dataclass
import math

from roboat.localization.local_state import vector

# A slalom target needs this many sightings, so a few false detections cannot become one.
SLALOM_TARGET_SIGHTINGS = 5
# Later slalom buoys must sit within this distance of the line through the previous one.
SLALOM_LINE_TOLERANCE_M = 2.5
# The gate is approached directly when the boat is off its line by less than this share of the
# distance left to the staging station, and steered at the point this far ahead on the line.
GATE_DIRECT_SLOPE = 0.25
GATE_LOOKAHEAD_M = 2.5
# The slalom path passes each buoy this far beyond the hull's clearance from it.
SLALOM_LANE_MARGIN_M = 0.5
# The boat steers at the point this far ahead on the slalom path.
SLALOM_LOOKAHEAD_M = 2.0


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


def hull_gap(pose, point, course):
    """Distance from a point to the hull rectangle, zero inside it."""
    forward = vector(pose.heading_deg)
    right = forward[1], -forward[0]
    along, across = project(point, pose.xy, forward), project(point, pose.xy, right)
    return math.hypot(max(0.0, abs(along) - course.length / 2), max(0.0, abs(across) - course.beam / 2))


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
            # Far enough out and close enough to the line, steer onto it at cruise. Otherwise line up
            # at a staging point on the gate normal first.
            staging = shift(center, normal, -(self.course.length + 0.25))
            if (along < -(self.course.length + 0.25) and distance(pose.xy, staging) > 0.40
                    and abs(across) > GATE_DIRECT_SLOPE * (-along - self.course.length)):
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
        if self.crossed and along >= self.task["exit_m"] - 0.32 and along > half_depth + close:
            return Demand(complete=True)
        # The point GATE_LOOKAHEAD_M ahead on the line through the center along the gate normal.
        return Demand(target=shift(center, normal, along + GATE_LOOKAHEAD_M))


class Slalom:
    """Weave past each buoy on its configured side along a smooth path, at cruise speed.

    The path runs through a pass point beside each buoy (half the beam, the buoy radius, the task
    clearance and a margin out from its center). Between pass points it follows a half cosine, so the
    hull is parallel to the slalom line abeam each buoy and turns hardest midway between them. The
    boat steers at the point SLALOM_LOOKAHEAD_M ahead on that path, and commits to the next buoy as it
    passes the last, so it never stops to line up.

    The hull rectangle is checked against the target and every buoy it has not yet cleared, and the
    boat's center must cross each buoy's station on the configured side with the hull's lateral extent
    clear of it. Either failure is an error, so a pass the estimate cannot vouch for is never credited.
    """

    def __init__(self, task, course):
        self.task, self.course = task, course
        self.forward = vector(task["heading_deg"])
        self.right = self.forward[1], -self.forward[0]
        self.close = course.raw["buoy_radius_m"] + task["clearance_m"]
        self.lane = course.beam / 2 + self.close + SLALOM_LANE_MARGIN_M
        self.last_station = None
        self.last_target = None
        self.index = 0
        self.target = None
        self.target_id = None
        self.pass_point = None
        self.anchor = None
        self.passed = []
        self.watch = []
        self.last_pass = None

    def _side(self):
        return 1 if self.task["sides"][self.index] == "starboard" else -1

    def _station(self, point):
        return project(point, (0, 0), self.forward)

    def _lateral(self, point):
        return project(point, (0, 0), self.right)

    def _candidate(self, memory, pose, now):
        candidates = []
        for buoy in memory.seen(self.task["color"], now):
            station = project(buoy.xy, (0, 0), self.forward)
            if (buoy.sightings >= SLALOM_TARGET_SIGHTINGS and project(buoy.xy, pose.xy, self.forward) > 1.5
                    and (self.last_station is None or station >= self.last_station + self.task["min_spacing_m"])
                    and (self.last_target is None
                         or abs(project(buoy.xy, self.last_target, self.right)) <= SLALOM_LINE_TOLERANCE_M)):
                candidates.append((station, buoy.id, buoy.xy))
        return min(candidates)[1:] if candidates else None

    def commit(self, target, anchor, ident=None):
        """Aim for target. The path starts at anchor: the last pass point, or the boat after a search.

        With a track id, the target follows that course-memory track as closer sightings refine it.
        """
        self.target, self.target_id = target, ident
        self.pass_point = shift(target, self.right, self._side() * self.lane)
        self.anchor = self._station(anchor), self._lateral(anchor)

    def _refine(self, memory):
        buoy = getattr(memory, "buoys", {}).get(self.target_id) if self.target_id is not None else None
        if buoy is not None and buoy.xy != self.target:
            self.target = buoy.xy
            self.pass_point = shift(self.target, self.right, self._side() * self.lane)

    def acquire(self, memory, pose, now):
        if self.target is None:
            found = self._candidate(memory, pose, now)
            if found is not None:
                self.commit(found[1], pose.xy, found[0])
        return self.target is not None

    def _path(self, station):
        """Lateral offset of the path at a station."""
        if self.pass_point is None:
            return self.anchor[1]
        (start, first), end, last = self.anchor, self._station(self.pass_point), self._lateral(self.pass_point)
        if station >= end or end - start < 1e-6:
            return last
        share = max(0.0, (station - start) / (end - start))
        return first + (last - first) * (1 - math.cos(math.pi * share)) / 2

    def _ahead(self, pose):
        station = self._station(pose.xy) + SLALOM_LOOKAHEAD_M
        lateral = self._path(station)
        return (station * self.forward[0] + lateral * self.right[0],
                station * self.forward[1] + lateral * self.right[1])

    def step(self, pose, memory=None, now=None):
        error = Demand(error="Slalom side or hull clearance could not be verified.")
        if self.target is not None and memory is not None:
            self._refine(memory)
        self.watch = [buoy for buoy in self.watch
                      if project(pose.xy, buoy, self.forward) < self.course.length / 2 + self.close + 0.5]
        for buoy in [*self.watch, *([self.target] if self.target is not None else [])]:
            if hull_gap(pose, buoy, self.course) < self.close:
                return error
        if self.target is not None and project(pose.xy, self.target, self.forward) >= 0:
            across = self._side() * project(pose.xy, self.target, self.right)
            if across < hull_radius(pose, self.right, self.course) + self.close:
                return error
            self.last_station = self._station(self.target)
            self.last_target = self.target
            self.passed.append(self.target)
            self.watch.append(self.target)
            self.last_pass = self.pass_point
            self.index += 1
            self.target = self.pass_point = self.target_id = None
            self.anchor = self._station(self.last_pass), self._lateral(self.last_pass)
        if self.target is None and self.index < len(self.task["sides"]) and memory is not None:
            found = self._candidate(memory, pose, now)
            if found is not None:
                self.commit(found[1], self.last_pass if self.last_pass is not None else pose.xy, found[0])
        if self.index == len(self.task["sides"]):
            # Hold the line until the stern clears the last buoy.
            return Demand(complete=True) if not self.watch else Demand(target=self._ahead(pose))
        if self.target is None:
            # Keep to the lane while the next buoy gathers sightings, then hand back to acquire or search.
            if self.anchor is not None and self._station(pose.xy) - self.anchor[0] < self.task["min_spacing_m"]:
                return Demand(target=self._ahead(pose), slow=True)
            return Demand()
        return Demand(target=self._ahead(pose))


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
    """Expanding square from origin, first leg along heading, at reduced thrust.

    A leg that would bring the boat within clearance of a point in avoid (the confirmed buoys when
    the search started), or nearer than it already is, is skipped for the next corner, so a search
    mid-course does not backtrack into buoys the boat has already mapped.
    """

    def __init__(self, origin, heading, spacing, avoid=(), clearance=0.0):
        self.target = origin
        self.avoid, self.clearance = tuple(avoid), clearance
        self.corners = self._corners(origin, heading, spacing)

    @staticmethod
    def _corners(point, heading, spacing):
        leg = 0
        while True:
            point = shift(point, vector(heading + 90 * (leg % 4)), spacing * (1 + leg // 2))
            leg += 1
            yield point

    def step(self, pose):
        if distance(pose.xy, self.target) <= 0.55:
            for _ in range(8):
                corner = next(self.corners)
                if all(segment_distance(point, self.target, corner)
                       >= min(self.clearance, distance(point, self.target)) - 1e-9 for point in self.avoid):
                    self.target = corner
                    break
        return Demand(target=self.target, slow=True)
