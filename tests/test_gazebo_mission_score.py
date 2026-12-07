"""Scoring a Gazebo mission against Gazebo truth, and recording that truth."""
import json
import math
import os
from pathlib import Path
import tempfile
import time
import unittest

from sim.gazebo.course import load_course, load_vehicle
from sim.gazebo.mission_score import Truth, score
from sim.gazebo.pilot_operator import TruthRecorder

T0 = 1000.0


def truth_run(seconds=20.0, step=0.05, speed=1.0):
    """The default spawn (origin, facing east), driving straight east."""
    rows = []
    for index in range(int(seconds / step) + 1):
        t = T0 + index * step
        rows.append({"t": t, "sim_ns": index, "east_m": speed * index * step, "north_m": 0.0,
                     "heading_deg": 90.0, "yaw_rad": 0.0})
    return rows


def record(t, kind, **data):
    return {"capture_seconds": t, "kind": kind, "data": data}


def evidence(outcome="complete", lateral_error_m=0.3, heading_error_deg=2.0):
    records = [record(T0, "mission_event", event="mission_start"),
               record(T0 + 0.1, "mission_task", event="task_start", task="gate")]
    for index in range(2, 199):
        t = T0 + index * 0.1
        # Local frame: x starboard of the start heading (south here), y ahead (east).
        records.append(record(t, "mission_command", task="gate", pose=[lateral_error_m, t - T0],
                              heading_deg=heading_error_deg))
    records.append(record(T0 + 19.9, "mission_task", event="task_end", task="gate", outcome=outcome))
    buoys = [{"id": 1, "color": "green", "xy_m": [-2.1, 9.0], "sightings": 40},
             {"id": 2, "color": "red", "xy_m": [2.0, 9.2], "sightings": 40},
             {"id": 3, "color": "blue", "xy_m": [5.0, 15.0], "sightings": 4}]
    records.append(record(T0 + 20.0, "mission_event", event="mission_end", outcome=outcome, reason="done", buoys=buoys))
    return records


class MissionScoreTests(unittest.TestCase):
    def setUp(self):
        self.course, self.vehicle = load_course(), load_vehicle()

    def test_scores_estimate_map_and_dock_in_the_mission_frame(self):
        report = score(evidence(), truth_run(), self.course, self.vehicle)
        self.assertTrue(report["passed"], report["problems"])
        self.assertEqual(report["seconds"], 20.0)
        self.assertEqual(report["segments"], [{"task": "gate", "outcome": "complete", "start_s": 0.1, "seconds": 19.8}])
        estimate = report["estimate"]["gate"]
        self.assertAlmostEqual(estimate["position_m"]["max"], 0.3, places=2)
        self.assertAlmostEqual(estimate["heading_deg"]["max"], 2.0, places=1)
        self.assertEqual(report["dock_distance_m"], 20.0)
        self.assertGreater(report["minimum_clearance_m"], self.course.minimum_clearance_m)
        errors = {buoy["id"]: buoy["error_m"] for buoy in report["map"]["buoys"]}
        self.assertEqual((errors["gate_green"], errors["gate_red"]), (0.1, 0.2))
        self.assertEqual([track["xy_m"] for track in report["map"]["spurious"]], [[5.0, 15.0]])

    def test_scores_each_cameras_buoy_range_and_bearing_against_truth(self):
        maps = []
        for index in range(10):
            t = T0 + 1 + index * 0.1
            east = t - T0  # the truth run's hull position
            # The green gate buoy (9, 2) from the hull, seen 10 % long with no bearing error.
            starboard, ahead = -2.0, 9.0 - east
            maps.append({"t": t, "objects": [
                {"kind": "buoy", "color": "green", "starboard_m": 1.1 * starboard, "ahead_m": 1.1 * ahead,
                 "cameras": ["zed_front"]},
                {"kind": "buoy", "color": "red", "starboard_m": 30.0, "ahead_m": 30.0, "cameras": ["zed_rear"]}]})
        report = score(evidence(), truth_run(), self.course, self.vehicle, map_rows=maps)["perception"]
        self.assertEqual(report["false_detections"], {"zed_rear": 10})
        (band,) = report["bands"]
        self.assertEqual((band["cameras"], band["range_m"], band["samples"]), ("zed_front", [6.0, 9.0], 10))
        self.assertAlmostEqual(band["range_error_mean_m"], 0.78, delta=0.01)  # 10 % of about 7.8 m
        self.assertEqual(band["bearing_error_mean_deg"], 0.0)

    def test_contacts_gaps_clearance_and_outcome_fail_the_run(self):
        truth = truth_run()
        del truth[100:110]  # half a second without a Gazebo pose
        for row in truth:
            row["north_m"] = 1.9  # brushing the green gate buoy
        report = score(evidence(outcome="aborted"), truth, self.course, self.vehicle,
                       [("roboat (1)", "gate_green (2)")])
        self.assertFalse(report["passed"])
        self.assertEqual(report["problems"], ["mission aborted", "buoy contact", "clearance below the course minimum",
                                              "incomplete truth"])

    def test_truth_interpolates_heading_through_north_and_not_across_gaps(self):
        truth = Truth([{"t": 0.0, "east_m": 0.0, "north_m": 0.0, "heading_deg": 358.0},
                       {"t": 0.1, "east_m": 1.0, "north_m": 0.0, "heading_deg": 4.0},
                       {"t": 2.0, "east_m": 2.0, "north_m": 0.0, "heading_deg": 4.0}])
        middle = truth.at(0.05)
        self.assertAlmostEqual(middle["east_m"], 0.5)
        self.assertAlmostEqual(math.remainder(middle["heading_deg"] - 1.0, 360), 0.0)
        self.assertIsNone(truth.at(1.0))
        self.assertIsNone(truth.at(2.5))


def write_pose(path, sequence, east):
    payload = {"schema_version": 1, "run_id": "test", "source": "gazebo/odometry", "sequence": sequence,
               "capture_seconds": T0 + sequence, "revision": "test", "kind": "pose", "valid": True,
               "data": {"sim_stamp_ns": sequence, "position_m": [east, 0.0, 0.0], "heading_deg": 90.0,
                        "yaw_rad": 0.0}}
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(payload) + "\n", encoding="utf-8")
    os.replace(temporary, path)


class TruthRecorderTests(unittest.TestCase):
    def wait_for(self, recorder, samples):
        deadline = time.monotonic() + 5
        while recorder.samples < samples and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(recorder.samples, samples)

    def test_records_each_new_gazebo_pose_once(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            write_pose(output / "pose.jsonl", 1, 0.0)
            with TruthRecorder(output, output / "run" / "truth.jsonl") as recorder:
                self.wait_for(recorder, 1)
                time.sleep(0.1)  # the same pose again is not a new sample
                write_pose(output / "pose.jsonl", 2, 0.5)
                self.wait_for(recorder, 2)
            rows = [json.loads(line) for line in (output / "run" / "truth.jsonl").read_text().splitlines()]
        self.assertEqual([(row["t"], row["east_m"]) for row in rows], [(T0 + 1, 0.0), (T0 + 2, 0.5)])

    def test_without_a_path_it_records_nothing(self):
        with tempfile.TemporaryDirectory() as directory:
            with TruthRecorder(Path(directory), None) as recorder:
                pass
        self.assertEqual(recorder.samples, 0)


if __name__ == "__main__":
    unittest.main()
