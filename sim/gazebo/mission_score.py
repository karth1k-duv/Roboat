"""Score a GPS-free Gazebo mission against Gazebo truth.

Inputs: Pilot's mission evidence (``mission-evidence/<run_id>.jsonl``), the Gazebo poses
that ``sim.gazebo.pilot_operator mission --truth`` recorded during the run, the seeded
course and the simulator's contact log. The report covers what the judges and the
estimator owner care about: outcome and time per task, hull clearance and contacts from
truth, the estimate's error against truth per task, the mapped buoys against the true
ones, how far from the dock the boat stopped and, given the recorded boat maps, each
camera's buoy range and bearing error by range.

    python3 -m sim.gazebo.mission_score --evidence RUN.jsonl --truth truth.jsonl --seed 3 \
        --contacts OUTPUT/contacts.jsonl --maps boat-maps.jsonl

The mission's local frame starts at the dock: x is starboard and y is ahead of the boat's
start heading, and headings are compass degrees from that start heading.
"""
from __future__ import annotations

import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path
import sys

from sim.gazebo.acceptance import hull_clearance
from sim.gazebo.course import DEFAULT_COURSE, DEFAULT_VEHICLE, layout, load_course, load_vehicle

TRUTH_GAP_S = 0.5  # Interpolate truth only between samples this close together.
MAP_MATCH_M = 2.0  # A mapped buoy farther than this from every true buoy of its color is spurious.
DETECTION_MATCH_M = 3.0  # A detection farther than this from every true buoy of its color is false.
RANGE_BAND_M = 3.0


def read_jsonl(path):
    with Path(path).open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def truth_row(capture_seconds, data):
    """One Gazebo pose record (the bridge's pose.jsonl) as a compact truth sample."""
    east, north, _ = data["position_m"]
    return {"t": capture_seconds, "sim_ns": data["sim_stamp_ns"], "east_m": east, "north_m": north,
            "heading_deg": data["heading_deg"], "yaw_rad": data["yaw_rad"]}


class Truth:
    def __init__(self, rows):
        self.rows = sorted(rows, key=lambda row: row["t"])
        if len(self.rows) < 2:
            raise ValueError("Truth needs at least two Gazebo poses")
        self.times = [row["t"] for row in self.rows]

    def at(self, t):
        """Truth interpolated at wall time t, or None outside the samples or across a gap."""
        index = bisect_right(self.times, t)
        if index == 0 or index == len(self.rows):
            return None
        before, after = self.rows[index - 1], self.rows[index]
        span = after["t"] - before["t"]
        if span > TRUTH_GAP_S:
            return None
        weight = (t - before["t"]) / span if span > 0 else 0.0
        turn = math.remainder(after["heading_deg"] - before["heading_deg"], 360)
        return {"east_m": before["east_m"] + weight * (after["east_m"] - before["east_m"]),
                "north_m": before["north_m"] + weight * (after["north_m"] - before["north_m"]),
                "heading_deg": (before["heading_deg"] + weight * turn) % 360}

    def between(self, start, end):
        return [row for row in self.rows if start <= row["t"] <= end]


class LocalFrame:
    """Gazebo east/north to the mission's dock frame, fixed at the true start pose."""

    def __init__(self, start):
        self.east, self.north, self.heading = start["east_m"], start["north_m"], start["heading_deg"]
        rad = math.radians(self.heading)
        self.sin, self.cos = math.sin(rad), math.cos(rad)

    def xy(self, east, north):
        de, dn = east - self.east, north - self.north
        return de * self.cos - dn * self.sin, de * self.sin + dn * self.cos

    def heading_deg(self, heading):
        return (heading - self.heading) % 360


def summary(values, digits=2):
    if not values:
        return None
    ordered = sorted(values)
    return {"median": round(ordered[len(ordered) // 2], digits), "p95": round(ordered[int(0.95 * (len(ordered) - 1))], digits),
            "max": round(ordered[-1], digits)}


def segments(records, t0):
    starts, rows = {}, []
    for record in records:
        data = record["data"]
        if record["kind"] != "mission_task":
            continue
        if data.get("event") == "task_start":
            starts[data["task"]] = record["capture_seconds"]
        elif data.get("event") == "task_end" and data.get("task") in starts:
            start = starts.pop(data["task"])
            rows.append({"task": data["task"], "outcome": data.get("outcome"), "start_s": round(start - t0, 1),
                         "seconds": round(record["capture_seconds"] - start, 1)})
    return rows


def estimate_errors(records, truth, frame):
    per_task = {}
    for record in records:
        data = record["data"]
        if record["kind"] != "mission_command" or data.get("pose") is None or data.get("heading_deg") is None:
            continue
        true = truth.at(record["capture_seconds"])
        if true is None:
            continue
        x, y = frame.xy(true["east_m"], true["north_m"])
        ex, ey = data["pose"]
        heading_error = abs(math.remainder(data["heading_deg"] - frame.heading_deg(true["heading_deg"]), 360))
        errors = per_task.setdefault(data.get("task") or "between", ([], []))
        errors[0].append(math.hypot(ex - x, ey - y))
        errors[1].append(heading_error)
    report = {task: {"samples": len(position), "position_m": summary(position), "heading_deg": summary(heading, 1)}
              for task, (position, heading) in per_task.items()}
    every = [value for position, _ in per_task.values() for value in position]
    headings = [value for _, heading in per_task.values() for value in heading]
    report["all"] = {"samples": len(every), "position_m": summary(every), "heading_deg": summary(headings, 1)}
    return report


def map_errors(tracks, course, frame):
    """Each true buoy's nearest mapped track of its color, and tracks that match no buoy."""
    truth = [(buoy.id, buoy.color, frame.xy(buoy.east_m, buoy.north_m)) for buoy in course.buoys]
    buoys = []
    for name, color, (x, y) in truth:
        distances = [math.hypot(track["xy_m"][0] - x, track["xy_m"][1] - y) for track in tracks if track["color"] == color]
        buoys.append({"id": name, "color": color, "error_m": round(min(distances), 2) if distances else None})
    spurious = [track for track in tracks
                if all(color != track["color"] or math.hypot(track["xy_m"][0] - x, track["xy_m"][1] - y) > MAP_MATCH_M
                       for _, color, (x, y) in truth)]
    return {"buoys": buoys, "tracks": len(tracks),
            "spurious": [{"color": track["color"], "xy_m": track["xy_m"], "sightings": track.get("sightings")}
                         for track in spurious]}


def boat_frame(true, east, north):
    """A world point as (starboard, ahead) of the true hull, the boat map's base_link axes."""
    de, dn = east - true["east_m"], north - true["north_m"]
    rad = math.radians(true["heading_deg"])
    return de * math.cos(rad) - dn * math.sin(rad), de * math.sin(rad) + dn * math.cos(rad)


def perception_errors(map_rows, truth, course, start, end):
    """Buoy range and bearing error against truth, per camera and true range band."""
    bands, false = {}, {}
    for row in map_rows:
        if not start <= row["t"] <= end:
            continue
        true = truth.at(row["t"])
        if true is None:
            continue
        for item in row["objects"]:
            if item.get("kind") != "buoy" or item.get("starboard_m") is None or item.get("ahead_m") is None:
                continue
            cameras = ",".join(item.get("cameras") or ["?"])
            seen = item["starboard_m"], item["ahead_m"]
            candidates = [boat_frame(true, buoy.east_m, buoy.north_m) for buoy in course.buoys
                          if buoy.color == item.get("color")]
            match = min(candidates, key=lambda point: math.dist(point, seen), default=None)
            if match is None or math.dist(match, seen) > DETECTION_MATCH_M:
                false[cameras] = false.get(cameras, 0) + 1
                continue
            true_range = math.hypot(*match)
            band = int(true_range // RANGE_BAND_M) * RANGE_BAND_M
            bearing = math.degrees(math.remainder(math.atan2(*seen) - math.atan2(*match), math.tau))
            bands.setdefault((cameras, band), []).append((math.hypot(*seen) - true_range, bearing))
    report = []
    for (cameras, band), errors in sorted(bands.items()):
        ranges, bearings = [e for e, _ in errors], [b for _, b in errors]
        report.append({"cameras": cameras, "range_m": [band, band + RANGE_BAND_M], "samples": len(errors),
                       "range_error_mean_m": round(sum(ranges) / len(ranges), 2),
                       "range_error_sd_m": round(_sd(ranges), 2),
                       "bearing_error_mean_deg": round(sum(bearings) / len(bearings), 2),
                       "bearing_error_sd_deg": round(_sd(bearings), 2)})
    return {"bands": report, "false_detections": false}


def _sd(values):
    mean = sum(values) / len(values)
    return math.sqrt(sum((value - mean) ** 2 for value in values) / len(values))


def score(records, truth_rows, course, vehicle, contact_pairs=(), map_rows=()):
    """Score one mission. records: the mission evidence; truth_rows: Truth samples;
    map_rows: perception boat maps that pilot_operator recorded (optional)."""
    if not records:
        raise ValueError("Mission evidence is empty")
    truth = Truth(truth_rows)
    records = sorted(records, key=lambda record: record["capture_seconds"])
    t0 = records[0]["capture_seconds"]
    end = next((record for record in records if record["data"].get("event") == "mission_end"), None)
    begin = next((record for record in records if record["data"].get("event") == "mission_start"), None)
    t_end = end["capture_seconds"] if end else records[-1]["capture_seconds"]
    start = truth.at(t0) or (truth.rows[0] if truth.rows[0]["t"] <= t0 + TRUTH_GAP_S else None)
    if start is None:
        raise ValueError("Truth does not cover the mission start")
    frame = LocalFrame(start)
    during = truth.between(t0, t_end)
    clearance = min((hull_clearance(course, vehicle, row["east_m"], row["north_m"], row["yaw_rad"]) for row in during),
                    default=None)
    gaps = [after["t"] - before["t"] for before, after in zip(during, during[1:])]
    stop = truth.at(t_end) or (during[-1] if during else None)
    outcome = end["data"].get("outcome") if end else "unfinished"
    contacts = [list(pair) for pair in contact_pairs]
    problems = []
    if outcome != "complete":
        problems.append(f"mission {outcome}")
    if contacts:
        problems.append("buoy contact")
    if clearance is not None and clearance < course.minimum_clearance_m:
        problems.append("clearance below the course minimum")
    if not gaps or max(gaps) > course.max_pose_gap_s:
        problems.append("incomplete truth")
    return {
        "passed": not problems,
        "problems": problems,
        "outcome": outcome,
        "reason": end["data"].get("reason") if end else None,
        "seconds": round(t_end - t0, 1),
        "segments": segments(records, t0),
        "contacts": contacts,
        "minimum_clearance_m": None if clearance is None else round(clearance, 2),
        "dock_distance_m": None if stop is None else round(math.hypot(*frame.xy(stop["east_m"], stop["north_m"])), 2),
        "truth_samples": len(during),
        "largest_truth_gap_s": round(max(gaps), 3) if gaps else None,
        "estimate": estimate_errors(records, truth, frame),
        "gyro_calibration": begin["data"].get("gyro_calibration") if begin else None,
        "map": map_errors(end["data"].get("buoys") or [], course, frame) if end else None,
        "perception": perception_errors(map_rows, truth, course, t0, t_end) if map_rows else None,
    }


def latest_contacts(path):
    if path is None or not Path(path).exists():
        return ()
    rows = read_jsonl(path)
    return tuple(tuple(pair) for pair in rows[-1]["data"]["collision_pairs"]) if rows else ()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--evidence", type=Path, required=True, help="Pilot's mission evidence for the run")
    parser.add_argument("--truth", type=Path, required=True, help="truth.jsonl from pilot_operator mission --truth")
    parser.add_argument("--contacts", type=Path, help="the session's contacts.jsonl")
    parser.add_argument("--maps", type=Path, help="boat-maps.jsonl from pilot_operator mission --maps")
    parser.add_argument("--course", type=Path, default=DEFAULT_COURSE)
    parser.add_argument("--vehicle", type=Path, default=DEFAULT_VEHICLE)
    parser.add_argument("--seed", type=int, help="the seed the Gazebo session laid the course out with")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    course = layout(load_course(args.course), args.seed)
    report = score(read_jsonl(args.evidence), read_jsonl(args.truth), course, load_vehicle(args.vehicle),
                   latest_contacts(args.contacts), read_jsonl(args.maps) if args.maps else ())
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
