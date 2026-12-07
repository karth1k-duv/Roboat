"""Associate colored buoys and feed re-observations of established tracks to the EKF."""

from dataclasses import dataclass
from math import hypot

from roboat.autonomy.goto import finite
from roboat.localization.local_state import MAP_MAX_AGE_S


MIN_SIGHTINGS = 3
# A track averages its sightings, each weighted by the inverse of its range variance, until it
# holds the precision of FREEZE_SIGHTINGS sightings at the base range sigma; then it freezes.
# Re-estimating a landmark from the current pose lets map and pose drift together, so later
# sightings only correct the pose. Far sightings are noisy (stereo error grows with range
# squared), so they move the track a little and do not freeze it.
FREEZE_SIGHTINGS = 10
ASSOCIATION_GATE_M = 1.15
# A sighting joins a track within this many range sigmas when that is wider than the base gate.
GATE_SIGMAS = 3.0
# Stereo range errors stay correlated for about this long (Gazebo, 8-12 m: 0.34 after 2 s), so a
# track counts the precision of sightings of one buoy at most once per this interval. Frames in
# between still average into the position, with a time share of that weight.
SIGHTING_CORRELATION_S = 1.0


@dataclass
class Buoy:
    id: int
    color: str
    x: float
    y: float
    last_seen: float
    sightings: int = 1
    pose_variance: float = 0.0  # Precision-weighted mean estimator position variance over the sightings.
    precision: float = 0.0  # Sum of the sightings' inverse observation variances while averaging.
    averaged: float = 0.0  # Capture time of the last sighting averaged in.

    @property
    def confidence(self):
        return min(1.0, self.sightings / 5)

    @property
    def confirmed(self):
        return self.sightings >= MIN_SIGHTINGS

    @property
    def xy(self):
        return self.x, self.y

    def sigma(self):
        """1-sigma of the mapped position: pose error when seen plus averaged observation noise."""
        return (self.pose_variance + 1 / self.precision) ** 0.5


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
        config = state.ekf.config
        freeze_precision = FREEZE_SIGHTINGS / config.buoy_range_sigma_m ** 2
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
        for index, (color, x, y, side, ahead, *_rest) in enumerate(observations):
            # A far sighting joins a track only within the gate at the map's range limit.
            gate = max(self.gate_m, GATE_SIGMAS * config.buoy_range_sigma(min(hypot(side, ahead),
                                                                           config.max_buoy_range_m)))
            for buoy in self.buoys.values():
                if buoy.color == color and (d := hypot(buoy.x - x, buoy.y - y)) <= gate:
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
                                   landmark_sigma_m=buoy.sigma())

        for index, (color, x, y, side, ahead, capture, _) in enumerate(observations):
            # Re-project with the corrected pose so the map follows the estimate.
            corrected = state.pose_at(capture)
            if corrected is not None:
                x, y = corrected.project(side, ahead)
            distance = hypot(side, ahead)
            far = distance > config.max_buoy_range_m
            precision = 1 / config.buoy_range_sigma(distance) ** 2
            if index in matched:
                buoy = matched[index]
                weight = 0.0
                if buoy.precision < freeze_precision and not far:
                    share = min(1.0, max(0.0, capture - buoy.averaged) / SIGHTING_CORRELATION_S)
                    buoy.precision += share * precision
                    weight = share * precision / buoy.precision
                    buoy.averaged = max(buoy.averaged, capture)
                buoy.x += weight * (x - buoy.x)
                buoy.y += weight * (y - buoy.y)
                buoy.pose_variance += weight * (pose_variance - buoy.pose_variance)
                buoy.sightings += 1
                buoy.last_seen = record.capture_seconds
            elif not far:
                self.next_id += 1
                self.buoys[self.next_id] = Buoy(self.next_id, color, x, y, record.capture_seconds,
                                                pose_variance=pose_variance, precision=precision, averaged=capture)

        self.buoys = {ident: buoy for ident, buoy in self.buoys.items()
                      if buoy.confirmed or now - buoy.last_seen <= 2.0}
        self._merge(freeze_precision)
        return True

    def _merge(self, freeze_precision):
        """Fold same-color tracks that drifted within the base gate into the better-measured one."""
        tracks = sorted(self.buoys.values(), key=lambda buoy: (-buoy.precision, buoy.id))
        for index, keep in enumerate(tracks):
            if keep.id not in self.buoys:
                continue
            for other in tracks[index + 1:]:
                if (other.id in self.buoys and other.color == keep.color
                        and hypot(other.x - keep.x, other.y - keep.y) <= self.gate_m):
                    if keep.precision < freeze_precision:
                        weight = other.precision / (keep.precision + other.precision)
                        keep.x += weight * (other.x - keep.x)
                        keep.y += weight * (other.y - keep.y)
                        keep.pose_variance += weight * (other.pose_variance - keep.pose_variance)
                        keep.precision = min(freeze_precision, keep.precision + other.precision)
                    keep.sightings += other.sightings
                    keep.last_seen = max(keep.last_seen, other.last_seen)
                    del self.buoys[other.id]

    def seen(self, color, now):
        return [buoy for buoy in self.buoys.values()
                if buoy.color == color and buoy.confirmed and 0 <= now - buoy.last_seen <= MAP_MAX_AGE_S]
