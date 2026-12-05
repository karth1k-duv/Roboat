"""Read the latest boat-relative perception snapshot for display."""

import io

from roboat.core.records import read_records


MAP_KINDS = {"buoy", "drop_zone", "drop_off"}
MAX_SNAPSHOT_CHARS = 65_536


def read_map_record(path):
    """Read the bounded shared record, keeping the perception payload and provenance."""
    if path is None:
        return None
    try:
        with path.open(encoding="utf-8") as stream:
            line = stream.readline(MAX_SNAPSHOT_CHARS + 1)
        if len(line) > MAX_SNAPSHOT_CHARS:
            raise ValueError("Map snapshot is too large.")
        return next(read_records(io.StringIO(line)))
    except (OSError, ValueError, StopIteration, RecursionError):
        return None


def read_map_snapshot(path, now):
    if path is None:
        return {"state": "unconfigured", "objects": []}
    record = read_map_record(path)
    if record is None:
        return {"state": "unavailable", "objects": []}

    if record.kind != "boat_map" or not record.valid or not now - 2 <= record.capture_seconds <= now + 0.25:
        return {"state": "stale", "objects": []}
    objects = record.data.get("objects")
    if not isinstance(objects, list):
        return {"state": "unavailable", "objects": []}
    markers = []
    for item in objects[:48]:
        if not isinstance(item, dict):
            continue
        kind, label = item.get("kind"), item.get("label")
        side, ahead = item.get("starboard_m"), item.get("ahead_m")
        if (
            isinstance(kind, str) and kind in MAP_KINDS
            and isinstance(label, str) and label.strip()
            and all(type(value) in (int, float) and -500 <= value <= 500 for value in (side, ahead))
        ):
            markers.append({"kind": kind, "label": label.strip()[:32],
                            "starboard_m": side, "ahead_m": ahead})
    return {"state": "current", "source": record.source, "sequence": record.sequence,
            "capture_seconds": record.capture_seconds, "revision": record.revision, "objects": markers}
