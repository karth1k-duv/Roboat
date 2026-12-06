"""Associate colored buoys and feed re-observations of established tracks to the EKF."""

from dataclasses import dataclass
from math import hypot

from roboat.autonomy.goto import finite
from roboat.localization.local_state import MAP_MAX_AGE_S


MIN_SIGHTINGS = 3
# A track averages its first sightings, then freezes. Re-estimating a landmark from the
# current pose lets map and pose drift together, so later sightings only correct the pose.
FREEZE_SIGHTINGS = 10
ASSOCIATION_GATE_M = 1.15


@dataclass
class Buoy:
    id: int
    color: str
    x: float
    y: float
    last_seen: float
    sightings: int = 1
    pose_variance: float = 0.0  # Mean estimator position variance over the sightings.

    @property
    def confidence(self):
        return min(1.0, self.sightings / 5)

    @property
    def confirmed(self):
        return self.sightings >= MIN_SIGHTINGS

    @property
    def xy(self):
        return self.x, self.y

    def sigma(self, observation_variance):
        """1-sigma of the mapped position: pose error when seen plus averaged observation noise."""
        return (self.pose_variance + observation_variance / min(self.sightings, FREEZE_SIGHTINGS)) ** 0.5


def _provenance(item, record, inputs):
    """Return the object's capture time and the identity of the camera frames behind it."""
    frames = []
    for camera in item.get("cameras") or ():
        source = inputs.get(camera) if isinstance(camera, str) else None
        if source is None:
            frames = None
            break
        frames.append((camera, source["sequence"], source["capture_seconds"]))
    if not frames:
        return record.capture_seconds, (record.run_id, record.source, record.sequence)
    capture = frames[0][2] if len(frames) == 1 else record.capture_seconds
    return capture, tuple(sorted((camera, sequence) for camera, sequence, _ in frames))


class CourseMemory:
    def __init__(self, gate_m=ASSOCIATION_GATE_M):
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
        estimate = state.estimate(now)
        pose_variance = 0.0 if estimate is None else estimate.position_sigma_m ** 2
        observation_variance = state.ekf.config.buoy_range_sigma_m ** 2
        inputs = {}
        for item in record.data.get("inputs") or ():
            if (isinstance(item, dict) and isinstance(item.get("source"), str)
                    and type(item.get("sequence")) is int and finite(item.get("capture_seconds"))
                    and record.capture_seconds <= item["capture_seconds"] <= now):
                inputs[item["source"]] = item
        observations = []
        for item in objects[:48]:
            if not isinstance(item, dict) or item.get("kind") != "buoy":
                continue
            color = item.get("color")
            side, ahead = item.get("starboard_m"), item.get("ahead_m")
            if (not isinstance(color, str) or not color or item.get("range_source") in (None, "stereo_uncalibrated")
                    or not all(finite(v) and abs(v) <= 500 for v in (side, ahead))):
                continue
            capture, identity = _provenance(item, record, inputs)
            seen_from = pose if capture == record.capture_seconds else state.pose_at(capture) or pose
            observations.append((color, *seen_from.project(side, ahead), side, ahead, capture, identity))

        candidates = []
        for index, (color, x, y, *_rest) in enumerate(observations):
            for buoy in self.buoys.values():
                if buoy.color == color and (d := hypot(buoy.x - x, buoy.y - y)) <= self.gate_m:
                    candidates.append((d, index, buoy.id))
        matched, claimed = {}, set()
        for _, index, ident in sorted(candidates):
            if index not in matched and ident not in claimed:
                matched[index] = self.buoys[ident]
                claimed.add(ident)

        # Established tracks are fixed landmarks for the EKF. Use each frame once per buoy.
        for index, buoy in matched.items():
            if buoy.confirmed:
                _, _, _, side, ahead, capture, identity = observations[index]
                state.observe_buoy(capture, side, ahead, buoy.xy, key=(buoy.id, identity),
                                   landmark_sigma_m=buoy.sigma(observation_variance))

        for index, (color, x, y, side, ahead, capture, _) in enumerate(observations):
            # Re-project with the corrected pose so the map follows the estimate.
            corrected = state.pose_at(capture)
            if corrected is not None:
                x, y = corrected.project(side, ahead)
            if index in matched:
                buoy = matched[index]
                weight = 1 / (buoy.sightings + 1) if buoy.sightings < FREEZE_SIGHTINGS else 0.0
                buoy.x += weight * (x - buoy.x)
                buoy.y += weight * (y - buoy.y)
                buoy.pose_variance += weight * (pose_variance - buoy.pose_variance)
                buoy.sightings += 1
                buoy.last_seen = record.capture_seconds
            else:
                self.next_id += 1
                self.buoys[self.next_id] = Buoy(self.next_id, color, x, y, record.capture_seconds,
                                                pose_variance=pose_variance)

        self.buoys = {ident: buoy for ident, buoy in self.buoys.items()
                      if buoy.confirmed or now - buoy.last_seen <= 2.0}
        return True

    def seen(self, color, now):
        return [buoy for buoy in self.buoys.values()
                if buoy.color == color and buoy.confirmed and 0 <= now - buoy.last_seen <= MAP_MAX_AGE_S]
