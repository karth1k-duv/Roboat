"""Fuse ranged buoy observations into the one-line boat map the dashboard reads.

The output stays within what roboat.core.map_snapshot.read_map_snapshot
accepts: a boat_map record with at most 48 objects of a known kind, a
nonempty label of at most 32 characters, and coordinates within 500 m.

Every object's starboard_m, ahead_m, bearing_deg and range_m are relative to
the boat origin (top-deck center) in the horizontal plane: range_m is the
horizontal distance from that origin to the fused position, hypot(starboard_m,
ahead_m), consistent with bearing_deg. It is not the camera's slant range
(Observation.range_m), which is measured from the lens.
"""

import math

from roboat.core.records import Record
from roboat.perception.frames import write_atomic
from roboat.perception.geometry import bearing_deg


LABELS = {"red": "Red buoy", "green": "Green buoy", "blue": "Blue buoy", "yellow": "Yellow buoy",
          "orange": "Orange buoy", "purple": "Purple buoy", "black": "Black buoy"}
MAX_OBJECTS = 48
MAX_COORDINATE_M = 500.0


def _round(value, digits):
    return round(value, digits) + 0.0  # + 0.0 turns -0.0 into 0.0


def _is_mappable(observation):
    # Uncalibrated stereo can be off by a factor of several, so it stays in the logs, never on the map.
    if observation.range_source == "stereo_uncalibrated":
        return False
    values = (observation.starboard_m, observation.ahead_m)
    return all(type(value) in (int, float) and math.isfinite(value) for value in values)


def _center(cluster):
    weights = [max(item.score, 1e-6) for item in cluster]
    total = sum(weights)
    starboard = sum(w * item.starboard_m for w, item in zip(weights, cluster)) / total
    ahead = sum(w * item.ahead_m for w, item in zip(weights, cluster)) / total
    return starboard, ahead


def _object(cluster):
    starboard, ahead = _center(cluster)
    best = max(cluster, key=lambda item: item.score)
    label = best.label
    return {
        "kind": "buoy",
        "label": LABELS.get(label, f"{label.title()} buoy")[:32],
        "color": label,
        "starboard_m": _round(starboard, 2),
        "ahead_m": _round(ahead, 2),
        "range_m": _round(math.hypot(starboard, ahead), 2),
        "bearing_deg": _round(bearing_deg(starboard, ahead), 1),
        "range_source": best.range_source,
        "cameras": sorted({item.camera for item in cluster}),
        "score": _round(best.score, 3),
    }


def fuse(observations, *, merge_m=0.75):
    """Merge ranged observations of the same label within merge_m of each other.

    Observations join the nearest cluster whose score-weighted center is
    within merge_m, highest score first. Unranged observations are dropped.
    """
    clusters = []
    for item in sorted(filter(_is_mappable, observations), key=lambda item: -item.score):
        nearest, nearest_distance = None, merge_m
        for cluster in clusters:
            if cluster[0].label != item.label:
                continue
            starboard, ahead = _center(cluster)
            distance = math.hypot(item.starboard_m - starboard, item.ahead_m - ahead)
            if distance <= nearest_distance:
                nearest, nearest_distance = cluster, distance
        if nearest is None:
            clusters.append([item])
        else:
            nearest.append(item)
    objects = [_object(cluster) for cluster in clusters]
    objects = [item for item in objects
               if abs(item["starboard_m"]) <= MAX_COORDINATE_M and abs(item["ahead_m"]) <= MAX_COORDINATE_M]
    return sorted(objects, key=lambda item: (item["range_m"], item["bearing_deg"]))[:MAX_OBJECTS]


def snapshot_record(objects, *, run_id, source, sequence, capture_seconds, revision, valid=True, inputs=None):
    data = {"objects": list(objects)}
    if inputs:
        data["inputs"] = inputs
    return Record(run_id, source, sequence, capture_seconds, revision, "boat_map", valid,
                  data)


def write_snapshot(path, record):
    """Atomically replace path with the record as a single JSON line.

    It is rewritten after every frame and is only useful while fresh, so it is
    not fsynced; the atomic replace alone keeps readers from a partial line.
    """
    write_atomic(path, (record.to_json() + "\n").encode("utf-8"), fsync=False)
