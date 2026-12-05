"""Associate colored buoys and correct translation against established tracks."""

from dataclasses import dataclass
from math import hypot
from statistics import median

from roboat.autonomy.goto import finite
from roboat.localization.local_state import MAP_MAX_AGE_S


MIN_SIGHTINGS = 3


@dataclass
class Buoy:
    id: int
    color: str
    x: float
    y: float
    last_seen: float
    sightings: int = 1

    @property
    def confidence(self):
        return min(1.0, self.sightings / 5)

    @property
    def confirmed(self):
        return self.sightings >= MIN_SIGHTINGS

    @property
    def xy(self):
        return self.x, self.y


class CourseMemory:
    def __init__(self, gate_m=1.15):
        self.dock = (0.0, 0.0)
        self.gate_m = gate_m
        self.buoys = {}
        self.next_id = 0
        self.last_map = None
        self.last_valid = None

    def current(self, now):
        return self.last_valid is not None and 0 <= now - self.last_valid <= MAP_MAX_AGE_S

    def observe(self, record, state, now):
        if not 0 <= now - record.capture_seconds <= MAP_MAX_AGE_S:
            return False
        if not record.valid:
            self.last_valid = None
            return False
        objects = record.data.get("objects")
        pose = state.pose_at(record.capture_seconds)
        if not isinstance(objects, list) or pose is None:
            return False
        self.last_valid = record.capture_seconds
        if (self.last_map is not None and record.capture_seconds <= self.last_map.capture_seconds):
            return False
        self.last_map = record
        observations = []
        for item in objects[:48]:
            if not isinstance(item, dict) or item.get("kind") != "buoy":
                continue
            color = item.get("color")
            side, ahead = item.get("starboard_m"), item.get("ahead_m")
            if (not isinstance(color, str) or not color or item.get("range_source") in (None, "stereo_uncalibrated")
                    or not all(finite(v) and abs(v) <= 500 for v in (side, ahead))):
                continue
            observations.append((color, *pose.project(side, ahead)))

        candidates = []
        for index, (color, x, y) in enumerate(observations):
            for buoy in self.buoys.values():
                if buoy.color == color and (d := hypot(buoy.x - x, buoy.y - y)) <= self.gate_m:
                    candidates.append((d, index, buoy.id))
        matched, claimed = {}, set()
        for _, index, ident in sorted(candidates):
            if index not in matched and ident not in claimed:
                matched[index] = self.buoys[ident]
                claimed.add(ident)
        corrections = [(buoy.x - observations[i][1], buoy.y - observations[i][2])
                       for i, buoy in matched.items() if buoy.confirmed]
        if corrections:
            dx, dy = (0.20 * median(axis) for axis in zip(*corrections))
            state.correct(dx, dy)
        else:
            dx = dy = 0.0

        for index, (color, x, y) in enumerate(observations):
            if index in matched:
                buoy = matched[index]
                weight = 1 / (buoy.sightings + 1) if not buoy.confirmed else 0.025
                buoy.x += weight * (x + dx - buoy.x)
                buoy.y += weight * (y + dy - buoy.y)
                buoy.sightings += 1
                buoy.last_seen = record.capture_seconds
            else:
                self.next_id += 1
                self.buoys[self.next_id] = Buoy(self.next_id, color, x + dx, y + dy, record.capture_seconds)

        self.buoys = {ident: buoy for ident, buoy in self.buoys.items()
                      if buoy.confirmed or now - buoy.last_seen <= 2.0}
        return True

    def seen(self, color, now):
        return [buoy for buoy in self.buoys.values()
                if buoy.color == color and buoy.confirmed and 0 <= now - buoy.last_seen <= MAP_MAX_AGE_S]
