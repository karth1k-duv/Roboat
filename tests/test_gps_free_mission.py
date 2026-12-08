import io
import json
import math
import os
from dataclasses import replace
from http.client import HTTPConnection
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import server
from roboat.autonomy.navigation import read_zed_yaw_batch
from roboat.autonomy.pilot_mission import flush_evidence, run_local_mission
from roboat.competition.scoring import score_records
from roboat.core.records import Record, read_records, write_record
from roboat.core.tuning import TuningStore
from roboat.localization.course_memory import SIGHTING_CORRELATION_S, Buoy, CourseMemory
from roboat.localization.local_state import EstimatorLimits, LocalPose, LocalState
from roboat.missions.behaviors import Gate, Return, Search, Slalom, segment_distance
from roboat.missions.mission_config import CONFIG, load_course
from roboat.missions.runner import Mission
from fake_gazebo import FakeGazebo, FakeGazeboFiles
from mission_harness import GatePose, Marker, SimPerception, practice_markers, suite, trial, yaw_record


def chart(sequence, now, *positions, valid=True):
    objects = [{"kind": "buoy", "color": color, "starboard_m": x, "ahead_m": y, "range_source": "stereo"}
               for color, x, y in positions]
    return Record("camera-run", "camera", sequence, now, "test", "boat_map", valid, {"objects": objects})


class EstimatorTests(unittest.TestCase):
    def setUp(self):
        self.course = load_course()
        self.state = LocalState(self.course.speed, 0)

    def gyro(self, sequence, now, yaw=0):
        return self.state.gyro(yaw_record("imu", "test", sequence, now, yaw))

    def test_full_rate_trapezoidal_turn_and_lagged_thrust_model(self):
        self.state.thrust = 0.5
        self.assertTrue(self.gyro(0, 0, 0))
        for i in range(1, 401):
            t = i / 400
            self.assertTrue(self.gyro(i, t, 180 * t))
        self.assertFalse(self.gyro(400, 1, 90))
        self.assertAlmostEqual(self.state.pose.heading_deg, 90)
        self.assertAlmostEqual(self.state.pose_at(0.5).heading_deg, 22.5)
        # Reference: first-order surge lag toward the thrust table, heading 90 t^2 degrees clockwise.
        thrust = self.state.ekf.thrust
        x = y = 0.0
        for i in range(1, 40001):
            t = (i - 0.5) / 40000
            speed = thrust.target_surge_mps(0.5) * -math.expm1(-t / thrust.speed_time_constant_s)
            heading = math.radians(90 * t * t)
            x += speed * math.sin(heading) / 40000
            y += speed * math.cos(heading) / 40000
        self.assertAlmostEqual(self.state.pose.x, x, delta=0.01)
        self.assertAlmostEqual(self.state.pose.y, y, delta=0.01)
        self.assertAlmostEqual(self.state.speed_mps,
                               thrust.target_surge_mps(0.5) * -math.expm1(-1 / thrust.speed_time_constant_s), places=3)
        self.assertFalse(self.state.valid(1.251))

    def test_bad_gyro_gap_or_restart_requires_a_new_origin(self):
        self.gyro(0, 0)
        self.assertFalse(self.gyro(2, 0.05))
        self.assertFalse(self.state.valid(0.05))
        self.assertFalse(self.gyro(3, 0.1))
        # The reason names the check, so a Gazebo or boat log says which part of the stream broke.
        self.assertEqual(self.state.failure, "A gyro interval is missing: sample 2 followed 0.")
        def sample(sequence, capture, device):
            return Record("gap", "test", sequence, capture, "test", "zed_yaw", True,
                          {"yaw_rate_dps": 0.0, "device_seconds": device})
        for record, reason in ((sample(2, 1.4, 1.4), "0.300 s between device samples"),
                               (sample(2, 1.05, 1.11), "capture time went backwards 0.050 s")):
            state = LocalState(self.course.speed, 1)
            state.gyro(sample(1, 1.1, 1.1))
            self.assertIsNone(state.failure)
            self.assertFalse(state.gyro(record))
            self.assertIn(reason, state.failure)
        state = LocalState(self.course.speed, 0)
        state.gyro(yaw_record("old", "test", 1, 0, 0))
        self.assertFalse(state.gyro(yaw_record("new", "test", 1, 0.1, 0)))
        self.assertFalse(state.valid(0.1))

    def test_magnetic_correction_uses_start_heading_and_rejects_outlier(self):
        self.gyro(0, 0, 100)
        self.assertTrue(self.state.magnetometer(357, 0))
        self.gyro(1, 0.1, 100)
        self.assertAlmostEqual(self.state.pose.heading_deg, 10)
        self.assertTrue(self.state.magnetometer(1, 0.1))  # 4 degrees from launch.
        self.assertTrue(4 < self.state.pose.heading_deg < 10)
        self.gyro(2, 0.2, 0)
        before = self.state.pose
        self.assertFalse(self.state.magnetometer(180, 0.2))
        self.assertEqual(self.state.pose, before)
        # A reading ahead of the gyro waits for the gyro and is fused at its own capture time.
        self.assertTrue(self.state.magnetometer(1, 0.25))
        self.assertEqual(self.state.stats["heading_updates"], 2)  # Launch reading and the 0.1 s reading.
        self.gyro(3, 0.3, 0)
        self.assertEqual(self.state.stats["heading_updates"], 3)

    def test_late_measurements_rewind_to_their_capture_time(self):
        def run(order):
            state = LocalState(self.course.speed, 0)
            state.set_thrust(0.4, 0)
            for i in range(0, 41):
                state.gyro(yaw_record("imu", "test", i, i / 40, 20))
                if order == "aligned" and i == 30:
                    state.set_thrust(0.2, 0.75)
                    state.observe_buoy(0.75, 1.0, 5.0, (1.5, 5.6), landmark_sigma_m=0.1)
            if order == "late":
                state.observe_buoy(0.75, 1.0, 5.0, (1.5, 5.6), landmark_sigma_m=0.1)
                state.set_thrust(0.2, 0.75)
            return state

        aligned, late = run("aligned"), run("late")
        for a, b in zip(aligned.ekf.state, late.ekf.state):
            self.assertAlmostEqual(a, b, places=12)
        self.assertGreater(late.stats["rewinds"], 0)
        self.assertEqual(late.stats["buoy_updates"], 1)
        self.assertFalse(late.observe_buoy(-1.0, 1.0, 5.0, (1.5, 5.6)))  # Older than the rewind window.

    def test_status_slows_on_ekf_invalid_and_holds_above_the_uncertainty_limit(self):
        state = LocalState(self.course.speed, 0, limits=EstimatorLimits(3.0, 0.8))
        state.gyro(yaw_record("imu", "test", 0, 0, 0))
        self.assertEqual((state.status(0).hold, state.status(0).slow), (False, False))
        state.set_thrust(0.6, 0)
        flags = []
        for i in range(1, 3001):  # Dead reckoning only: uncertainty grows without buoys.
            state.gyro(yaw_record("imu", "test", i, i / 10, 0))
            status = state.status(i / 10)
            flags.append((status.slow, status.hold))
            if status.hold:
                break
        first_slow = flags.index((True, False))
        self.assertGreater(first_slow, 0)
        self.assertEqual(flags[-1], (False, True))
        self.assertLess(first_slow, len(flags) - 1)
        self.assertFalse(state.valid(len(flags) / 10))
        self.assertGreater(status.position_sigma_m, 3.0)
        self.assertIn("uncertainty", status.reason)

    def test_memory_feeds_confirmed_buoys_to_the_ekf_once_per_frame(self):
        memory = CourseMemory()
        for i in range(3):
            now = i / 10
            self.gyro(i, now)
            observation = chart(i, now, ("red", 1, 6), ("green", 1, 6))
            self.assertTrue(memory.observe(observation, self.state, now))
            self.assertFalse(memory.observe(observation, self.state, now))
        red, green = memory.buoys.values()
        self.assertNotEqual(red.id, green.id)
        self.assertEqual(red.sightings, 3)
        self.assertTrue(red.confirmed)
        self.assertEqual(self.state.stats["buoy_updates"], 0)

        # The thrust model says the boat moves, but the buoy stays put: re-observations hold the pose.
        twin = LocalState(self.course.speed, 0)
        for i in range(3):
            twin.gyro(yaw_record("imu", "test", i, i / 10, 0))
        for state in (self.state, twin):
            state.set_thrust(0.5, 0.2)
        for i in range(3, 15):
            now = i / 10
            self.gyro(i, now)
            twin.gyro(yaw_record("imu", "test", i, now, 0))
            memory.observe(chart(i, now, ("red", 1, 6)), self.state, now)
        self.assertGreater(self.state.stats["buoy_updates"], 8)
        self.assertGreater(twin.pose.y, 0.4)
        self.assertLess(abs(self.state.pose.y), 0.7 * twin.pose.y)
        frozen = red.xy
        memory.observe(chart(15, 1.5, ("red", 1, 3)), self.state, 1.5)
        self.assertEqual(red.xy, frozen)  # Established tracks no longer follow the pose.
        self.assertGreater(red.confidence, green.confidence)
        self.assertFalse(memory.observe(chart(16, 1.6, valid=False), self.state, 1.6))
        self.assertFalse(memory.current(1.6))
        self.assertEqual(memory.seen("red", 3), [])
        self.assertIn(red.id, memory.buoys)
        self.assertEqual(memory.dock, (0, 0))

    def test_far_sightings_weigh_less_and_duplicate_tracks_merge(self):
        config = self.state.ekf.config
        self.assertGreater(config.buoy_range_sigma(12), 2 * config.buoy_range_sigma(4))
        with self.assertRaises(ValueError):
            replace(config, buoy_range_sigma_per_m2=-0.001)
        memory = CourseMemory()
        # A buoy at 11-12 m maps less precisely than one at 4 m, and sightings 1.2 m apart there,
        # beyond the 1.15 m base gate but within three range sigmas, stay on one track.
        for i in range(9):
            self.gyro(i, i / 10)
            far = 10.8 if i % 2 else 12
            memory.observe(chart(i, i / 10, ("red", 0, far), ("green", -1, 4)), self.state, i / 10)
        red, green = sorted(memory.buoys.values(), key=lambda buoy: buoy.color != "red")
        self.assertEqual((red.sightings, green.sightings), (9, 9))
        self.assertLess(red.precision, green.precision / 3)
        self.assertGreater(red.sigma(), green.sigma())
        # A second track that drifts within the base gate folds into the better-measured one.
        memory.buoys[99] = replace(red, id=99, x=red.x + 0.5, sightings=4, precision=red.precision / 10)
        self.gyro(9, 0.9)
        memory.observe(chart(9, 0.9, ("red", 0, 11)), self.state, 0.9)
        self.assertEqual(sorted(memory.buoys), [red.id, green.id])
        self.assertEqual(red.sightings, 10 + 4)

    def test_correlated_frames_count_once_per_correlation_interval(self):
        memory = CourseMemory()
        precision = 1 / self.state.ekf.config.buoy_range_sigma(5) ** 2
        for i in range(11):  # One second of frames at 10 Hz.
            self.gyro(i, i / 10)
            memory.observe(chart(i, i / 10, ("red", 0, 5)), self.state, i / 10)
        (red,) = memory.buoys.values()
        self.assertEqual(red.sightings, 11)
        self.assertAlmostEqual(red.precision, precision * (1 + 1.0 / SIGHTING_CORRELATION_S), places=6)

    def test_far_buoys_stay_off_the_map_and_correct_only_the_bearing(self):
        self.assertEqual(self.state.ekf.config.max_buoy_range_m, 12)
        memory = CourseMemory()
        for i in range(4):
            self.gyro(i, i / 10)
            memory.observe(chart(i, i / 10, ("red", 0, 20)), self.state, i / 10)
        self.assertEqual(memory.buoys, {})  # A far buoy starts no track.
        memory.buoys[1] = Buoy(1, "red", 0.0, 13.5, 0.3, sightings=5, precision=50.0)
        before = self.state.pose
        self.gyro(4, 0.4)
        self.assertTrue(memory.observe(chart(4, 0.4, ("red", 0, 15)), self.state, 0.4))
        track = memory.buoys[1]
        self.assertEqual((track.xy, track.sightings), ((0.0, 13.5), 6))  # Seen, not moved.
        self.assertEqual(self.state.stats["buoy_updates"], 1)
        # Dead ahead at the mapped bearing: the 1.5 m range disagreement moves nothing.
        self.assertAlmostEqual(self.state.pose.y, before.y, places=9)

    def test_slalom_targets_need_sightings_and_the_buoy_line(self):
        def seen(*buoys):
            return SimpleNamespace(seen=lambda color, now: [SimpleNamespace(id=i, xy=xy, sightings=n)
                                                            for i, (xy, n) in enumerate(buoys)])
        slalom = Slalom(self.course.tasks[1], self.course)
        pose = LocalPose(0, 0)
        self.assertFalse(slalom.acquire(seen(((0, 8), 4)), pose, 0))
        self.assertTrue(slalom.acquire(seen(((0, 8), 5)), pose, 0))
        slalom.last_station, slalom.last_target, slalom.target = 8, (0, 8), None
        # A false detection 3.6 m off the line is nearer along the course than the real next buoy.
        self.assertTrue(slalom.acquire(seen(((-3.6, 14), 9), ((0.3, 16), 9)), pose, 0))
        self.assertEqual(slalom.target, (0.3, 16))

    def test_republished_camera_frame_is_fused_once(self):
        memory = CourseMemory()

        def fused(sequence, now, frame):
            buoy = {"kind": "buoy", "color": "red", "starboard_m": 1, "ahead_m": 6, "range_source": "stereo",
                    "cameras": ["zed_front"]}
            inputs = [{"source": "zed_front", "sequence": frame, "capture_seconds": now, "revision": "test",
                       "valid": True}]
            return Record("camera-run", "camera", sequence, now, "test", "boat_map", True,
                          {"objects": [buoy], "inputs": inputs})

        for i in range(4):
            self.gyro(i, i / 10)
            memory.observe(fused(i, i / 10, i), self.state, i / 10)
        self.assertEqual(self.state.stats["buoy_updates"], 1)
        # A later map that republishes camera frame 3 adds no new evidence.
        record = fused(4, 0.45, 3)
        record.data["inputs"][0]["capture_seconds"] = 0.45
        self.gyro(4, 0.5)
        memory.observe(record, self.state, 0.5)
        self.assertEqual(self.state.stats["duplicates"], 1)

    def test_rollover_reader_preserves_full_rate_sign_timing_and_provenance(self):
        path = Path(self.enterContext(tempfile.TemporaryDirectory())) / "zed1-yaw.json"
        snapshot = {"schema_version": 1, "source": "zed1", "stream_id": "boot", "revision": "abc",
                    "samples": [[n, 100 + n / 400, n * 2500000, 10] for n in range(1, 41)]}
        path.write_text(json.dumps(snapshot), encoding="utf-8")
        samples, mag = read_zed_yaw_batch(path.parent, 100.12, after=("boot", 20))
        self.assertEqual([item.sequence for item in samples], list(range(21, 41)))
        self.assertEqual(samples[0].data, {"yaw_rate_dps": -10, "device_seconds": 0.0525})
        self.assertEqual(samples[0].revision, "abc")
        self.assertIsNone(mag)
        self.assertEqual(read_zed_yaw_batch(path.parent, 100.6), ((), None))
        self.assertEqual(read_zed_yaw_batch(path.parent, 100.01), ((), None))


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.course = load_course()

    def test_fixtures_refuse_gnss_and_require_versioned_configuration(self):
        mission = Mission(self.course, "test", "test", 0, simulated=True)
        for kind in ("gps", "gnss", "gps_fix", "external_pose"):
            with self.subTest(kind=kind), self.assertRaisesRegex(ValueError, "GPS-free mission refuses"):
                mission.ingest(Record("gps-run", "receiver", 1, 0, "test", kind, True, {}), 0)
        self.assertFalse(mission.inputs)
        path = Path(self.enterContext(tempfile.TemporaryDirectory())) / "course.json"
        path.write_text(json.dumps({**self.course.raw, "gps_free": False}), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "gps_free"):
            load_course(path)
        path.write_text(json.dumps({**self.course.raw, "version": True}), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "version"):
            load_course(path)

    def test_gate_and_slalom_do_not_credit_center_only_passage(self):
        gate = Gate(self.course.tasks[0], self.course)
        gate.geometry = ((0, 0), (1, 0), (0, 1), 4)
        self.assertFalse(gate.step(LocalPose(0, -2.7)).complete)
        self.assertFalse(gate.step(LocalPose(0, 0.5)).complete)
        self.assertTrue(gate.step(LocalPose(0, 2.9)).complete)
        self.assertIn("aperture", gate.step(LocalPose(1.5, 0.3)).error)
        slalom = Slalom(self.course.tasks[1], self.course)
        slalom.commit((0, 0), (0, -8))
        # The center crossing on the wrong side, or a hull that reaches the buoy, is never credited.
        self.assertIn("Slalom side", slalom.step(LocalPose(-1.5, 0)).error)
        self.assertIn("Slalom side", slalom.step(LocalPose(0.9, -0.5)).error)
        slalom = Slalom(self.course.tasks[1], self.course)
        slalom.commit((0, 0), (0, -8))
        self.assertIsNotNone(slalom.step(LocalPose(1.5, -0.1)).target)
        self.assertEqual(slalom.index, 0)
        slalom.step(LocalPose(1.5, 0.1))
        self.assertEqual(slalom.index, 1)
        self.assertEqual(slalom.passed, [(0, 0)])
        # Turning hard toward the next side swings the stern into the buoy just passed: still checked.
        self.assertIn("Slalom side", slalom.step(LocalPose(1.2, 1.0, 60)).error)

    def test_slalom_path_is_parallel_abeam_each_buoy_and_commits_while_passing(self):
        task = self.course.tasks[1]
        slalom = Slalom(task, self.course)
        slalom.commit((0, 24), (0, 14))
        lane = slalom.lane
        self.assertAlmostEqual(slalom._path(24), lane)
        self.assertAlmostEqual(slalom._path(23), lane, delta=0.06)
        self.assertAlmostEqual(slalom._path(14), 0)
        self.assertAlmostEqual(slalom._path(19), lane / 2)
        track = SimpleNamespace(id=1, xy=(0.1, 32), sightings=6)
        memory = SimpleNamespace(seen=lambda color, now: [track], buoys={1: track})
        demand = slalom.step(LocalPose(lane, 24.05), memory, 0.7)
        self.assertEqual(slalom.index, 1)
        self.assertEqual(slalom.target, (0.1, 32))
        # The path to the next buoy starts at the last pass point, and the boat aims along it at cruise.
        self.assertAlmostEqual(slalom.anchor[1], lane)
        self.assertFalse(demand.slow)
        self.assertGreater(demand.target[1], 24.05)
        # Closer sightings move the track, and the target and its pass point follow it.
        track.xy = (0.4, 31.8)
        slalom.step(LocalPose(0, 25), memory, 0.8)
        self.assertEqual(slalom.target, (0.4, 31.8))
        self.assertAlmostEqual(slalom._path(31.8), 0.4 + slalom._side() * lane)

    def test_return_lane_follows_the_mapped_slalom_line(self):
        task = next(task for task in self.course.tasks if task["task"] == "return")
        lane = task["lane"]
        memory = SimpleNamespace(dock=(0.0, 0.0))
        # Slalom mapped 6 degrees to starboard of the start heading, as after a start a few degrees off.
        along = math.sin(math.radians(6)), math.cos(math.radians(6))
        passed = [(24 * along[0], 24 * along[1]), (32 * along[0] + 0.1, 32 * along[1]),
                  (48 * along[0], 48 * along[1])]
        route = Return(task, memory, passed).route
        self.assertEqual(route[-1], (0.0, 0.0))
        side = 1 if lane["side"] == "starboard" else -1
        last = passed[-1]
        for point, station in zip(route[:2], (48 + lane["beyond_m"], 0)):
            # Offset to the configured side of the mapped line, not of the start heading.
            across = (point[0] * along[1] - point[1] * along[0]) * side
            self.assertAlmostEqual(across, lane["offset_m"], places=1)
            self.assertAlmostEqual(point[0] * along[0] + point[1] * along[1], station, places=1)
        # Every leg keeps the lane offset less the hull from the last buoy.
        self.assertGreater(segment_distance(last, (route[0][0], route[0][1]), route[1]), lane["offset_m"] - 0.5)
        # Without two passed slalom buoys the fixed dock-frame waypoints remain.
        fallback = Return(task, memory, passed[:1]).route
        self.assertEqual(fallback, [*(tuple(point) for point in task["waypoints_m"]), (0.0, 0.0)])

    def test_search_spiral_expands_and_timeout_fallback_is_logged(self):
        search = Search((0, 0), 0, 2)
        point = (0, 0)
        expected = [(0, 2), (2, 2), (2, -2), (-2, -2), (-2, 4)]
        for target in expected:
            point = search.step(LocalPose(*point)).target
            self.assertAlmostEqual(point[0], target[0])
            self.assertAlmostEqual(point[1], target[1])
        # A mapped buoy behind the origin: the leg that would pass it is skipped, not driven.
        search = Search((0, 0), 0, 2, avoid=[(1, -2)], clearance=1.7)
        point, visited = (0, 0), []
        for _ in range(3):
            point = search.step(LocalPose(*point)).target
            visited.append(tuple(round(value, 6) for value in point))
        self.assertEqual(visited, [(0, 2), (2, 2), (-2, -2)])
        task = {**self.course.tasks[0], "timeout_s": 1, "fallback": "skip"}
        mission = Mission(replace(self.course, raw={**self.course.raw, "tasks": [task]}), "test", "test", 0,
                          simulated=True)
        for i in range(12):
            now = i / 10
            mission.ingest(yaw_record("test", "test", i, now, 0), now)
            mission.ingest(chart(i, now), now)
            mission.step(now)
        events = [r.data for r in mission.records if r.kind == "mission_task"]
        self.assertIn("search", [r["event"] for r in events])
        self.assertEqual(events[-1]["outcome"], "failed_skipped")
        self.assertEqual(mission.status, "partial")

    def test_timed_heading_leg_and_stale_perception_hold(self):
        task = {**self.course.tasks[0], "transition": {"heading_deg": 90, "duration_s": 1}}
        mission = Mission(replace(self.course, raw={**self.course.raw, "tasks": [task]}), "test", "test", 0,
                          simulated=True)
        for i in range(8):
            now = i / 10
            mission.ingest(yaw_record("test", "test", i, now, 0), now)
            if i == 0:
                mission.ingest(chart(i, now), now)
            command = mission.step(now)
            if 0 < i <= 5:
                self.assertGreater(command.left, command.right)
            if i > 5:
                self.assertEqual((command.status, command.left, command.right), ("holding", 0, 0))
        self.assertLess(mission.leg_motion_s, 1)

    def test_simulated_perception_respects_fov_range_and_dropouts(self):
        camera = SimPerception(0, (Marker(0, 4, "red"), Marker(5, 0, "green"), Marker(0, 16, "blue")),
                               revision="test", fov_deg=60, range_m=10, noise_m=0, dropout=0,
                               false_positive=0, frame_dropout=0)
        data = camera.capture(GatePose(0, 0, 0), 1, "test")
        self.assertEqual(data.kind, "boat_map")
        self.assertEqual([item["color"] for item in data.data["objects"]], ["red"])
        camera.dropout = 1
        self.assertEqual(camera.capture(GatePose(0, 0, 0), 2, "test").data["objects"], [])
        camera.frame_dropout = 1
        self.assertIsNone(camera.capture(GatePose(0, 0, 0), 3, "test"))

    def test_full_course_serialized_provenance_and_practice_scoring(self):
        stream = io.StringIO()
        result = trial(self.course, 0, revision="test", emit=lambda record: write_record(stream, record))
        self.assertTrue(result["passed"], result)
        self.assertTrue(result["returned_to_dock"])
        stream.seek(0)
        records = list(read_records(stream))
        self.assertEqual([r.sequence for r in records], list(range(1, len(records) + 1)))
        self.assertEqual([r.data["task"] for r in records if r.data.get("event") == "task_start"],
                         [task["task"] for task in self.course.tasks])
        self.assertEqual([r.data["outcome"] for r in records if r.data.get("event") == "task_end"],
                         ["complete", "complete", *["skipped"] * 5, "complete"])
        phases = {r.data.get("event") for r in records if r.kind == "mission_task" and r.data["task"] == "slalom"}
        self.assertTrue({"transition", "execute"} <= phases)
        # Each commitment names its mapped target, and the end record keeps the buoy map for replay.
        targets = [r.data for r in records if r.kind == "mission_task" and r.data.get("event") == "execute"
                   and r.data["task"] in ("gate", "slalom")]
        self.assertEqual([t.get("buoy_index") for t in targets], [None, 0, 1, 2, 3])
        self.assertTrue(all(len(t["target_m"]) == 2 for t in targets))
        end = next(r.data for r in records if r.data.get("event") == "mission_end")
        self.assertEqual(sorted(b["color"] for b in end["buoys"])[:3], ["blue"] * 3)
        self.assertTrue({"green", "red"} <= {b["color"] for b in end["buoys"]})
        commands = [r for r in records if r.kind == "mission_command" and r.valid]
        self.assertTrue(commands)
        for command in commands:
            self.assertTrue(command.data["gps_free"])
            self.assertTrue(all(ref["valid"] and ref["capture_seconds"] <= command.capture_seconds
                                and ref["first_sequence"] <= ref["sequence"] and ref["revision"] == "test"
                                for ref in command.data["inputs"]))
        rules = json.loads((CONFIG / "competition-2025-practice.json").read_text(encoding="utf-8"))
        score = score_records(records, rules, result["run_id"])
        self.assertEqual(score["subtotal"], 0)
        self.assertEqual(score["mission_evidence"]["outcome"], "complete")
        self.assertEqual(score["mission_evidence"]["contacts"], 0)
        self.assertEqual(score["mission_evidence"]["command_sources"], ["course-camera", "virtual-mixer", "virtual-zed"])

    def test_100_seed_regression_per_behavior(self):
        workers = max(1, min(8, (os.cpu_count() or 1) - 1))
        for scenario in ("gate", "slalom", "full"):
            with self.subTest(scenario=scenario):
                result = suite(self.course, scenario, 100, 0, "test", workers=workers)
                self.assertEqual(result["outcomes"], {"passed": 100}, result["failures"])
                self.assertEqual(result["contacts"], 0)
                self.assertGreater(result["minimum_clearance_m"], 0)
                # Estimate against truth. With fixed buoy range noise and the 2026-12-06 filter
                # settings the full course reached 4.8 m and 9.5° here and failed 7 of 100 runs.
                self.assertLess(result["max_position_error_m"], 3.5)
                self.assertLess(result["max_heading_error_deg"], 6.5)
                self.assertLess(result["mean_rms_position_error_m"], 0.75)

    def test_same_seed_gives_the_same_run(self):
        first, second = (trial(self.course, 17, "slalom", emit=lambda _: None) for _ in range(2))
        self.assertEqual(first, second)
        self.assertEqual(suite(self.course, "gate", 3, 5, "test"), suite(self.course, "gate", 3, 5, "test", workers=2))


class PilotMissionTests(unittest.TestCase):
    def setUp(self):
        self.now = 1000.0
        self.enterContext(patch.object(server.time, "monotonic", lambda: self.now))
        self.enterContext(patch.object(server.time, "time", lambda: self.now))
        self.control = server.Control(100, True, pilot_password="fake-password", simulation_only=True)
        self.sequence = 0

    def arm_simulation(self):
        self.control.serial_feedback(None, False, (0, 0))
        self.lease = self.control.arm()["lease"]
        self.control.serial_feedback(self.lease, True, (0, 0))
        self.drive()

    def drive(self, **overrides):
        self.sequence += 1
        return self.control.drive({"seq": self.sequence, "lease": self.lease, "forward": 0,
                                   "turn": 0, "power": 100, **overrides})

    def tick(self, *, perception=True, browser=True, heartbeat=True, yaw=True, **limits):
        if browser:
            self.drive(**limits)
        self.control.serial_feedback(self.lease, True, self.control.target)
        if heartbeat:
            self.control.mission_heartbeat(self.token)
        record = chart(self.tick_number, self.now, ("green", -2, 8), ("red", 2, 8))
        samples = [yaw_record("imu", "test", self.tick_number, self.now, 0)] if yaw else []
        self.control.mission_tick(self.run, samples, record if perception else None, None, now=self.now)
        self.tick_number += 1
        self.now += 0.1

    def running(self, *, journal=False):
        self.arm_simulation()
        self.control.nav_fix = None
        reply = self.control.mission_start({"gps_free": True}, self.lease)
        self.token, self.run, self.tick_number = reply["heartbeat_token"], self.control.local_mission, 0
        if journal:
            flush_evidence(self.control)
        for _ in range(4):
            self.tick()
        self.assertNotEqual(self.control.target, (0, 0))
        self.assertIsNone(self.control.nav_fix)

    def assert_neutral(self):
        self.assertEqual(self.control.target, (0, 0))
        self.assertEqual(self.control.u92_target, (0, 0))

    def test_mission_reads_the_server_tuning_store_outside_the_lock(self):
        directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
        store = TuningStore(directory / "custom-tuning.json")
        current = store.load("guidance")
        current["values"]["/heading_kp"] = 1.5
        store.save("guidance", current)
        self.control.tuning_store = store
        lock_free = []
        original = server.MissionTuning

        def probe(*args, **kwargs):
            def try_lock():
                acquired = self.control.lock.acquire(blocking=False)
                if acquired:
                    self.control.lock.release()
                lock_free.append(acquired)
            thread = threading.Thread(target=try_lock)
            thread.start()
            thread.join()
            return original(*args, **kwargs)

        with (patch.dict(os.environ, {"ROBOAT_TUNING": str(directory / "elsewhere.json")}),
              patch.object(server, "MissionTuning", probe)):
            self.running()
        mission = self.run.mission
        self.assertEqual(lock_free, [True])
        self.assertEqual(mission.gains.heading_kp, 1.5)
        self.assertEqual(mission.tuning.watchers["guidance"].path, store.path)
        self.assertTrue(mission.tuning.deferred)

    def test_stop_mid_mission_invalidates_output_and_late_ticks(self):
        self.running()
        generation = self.control.propulsion_generation
        self.control.stop()
        self.assertGreater(self.control.propulsion_generation, generation)
        self.assertIsNone(self.control.lease)
        self.assertTrue(self.control.stop_pending)
        self.assertFalse(self.control.mission_state()["active"])
        self.control.mission_tick(self.run, [], None, None, now=self.now)
        self.control.mission_heartbeat(self.token)
        self.assert_neutral()
        self.assertTrue(any(r.data.get("event") == "operator_intervention" for r in self.run.mission.records))

    def test_manual_override_disarms_even_with_an_active_heartbeat(self):
        self.running()
        self.drive(turn=-0.4)
        self.assert_neutral()
        self.assertIsNone(self.control.lease)
        self.assertIn("Manual input", self.control.mission_state()["reason"])

    def test_350_ms_operator_link_pause_and_60_second_idle_disarm(self):
        self.running()
        last_drive = self.control.last_drive
        self.now = last_drive + 0.35
        self.control.last_ack = self.now
        self.control.status()
        self.assert_neutral()
        self.assertEqual(self.control.lease, self.lease)
        self.assertTrue(self.control.link_paused)
        self.assertIn("Pilot link", self.control.mission_state()["reason"])
        self.drive()
        self.assert_neutral()
        self.assertFalse(self.control.mission_state()["active"])
        self.now = self.control.last_drive + 60
        self.control.last_ack = self.now
        self.control.status()
        self.assertIsNone(self.control.lease)

    def test_lease_or_motor_link_loss_holds_both_outputs(self):
        for failure in ("lease", "motor_link"):
            with self.subTest(failure=failure):
                self.control = server.Control(100, True, pilot_password="fake-password", simulation_only=True)
                self.running()
                if failure == "lease":
                    self.control.lease = None
                    self.control.status()
                    reason = "disarmed"
                else:
                    self.control.serial_lost()
                    reason = "Motor link disconnected"
                self.assert_neutral()
                self.assertFalse(self.control.mission_state()["active"])
                self.assertIn(reason, self.control.mission_state()["reason"])

    def test_mission_heartbeat_is_independent_of_neutral_operator_packets(self):
        self.running()
        for _ in range(12):
            self.tick(heartbeat=False)
        self.assert_neutral()
        self.assertEqual(self.control.lease, self.lease)
        self.assertIn("heartbeat", self.control.mission_state()["reason"])

    def test_stale_perception_holds_even_with_healthy_lease_and_imu(self):
        self.running()
        for _ in range(7):
            self.tick(perception=False)
        self.assertTrue(self.control.mission_state()["active"])
        self.assert_neutral()
        self.assertEqual(self.run.mission.records[-1].data["status"], "holding")

    def test_invalid_estimator_cannot_apply_thrust(self):
        self.running()
        for _ in range(4):
            self.tick(yaw=False)
        self.assert_neutral()
        self.tick()
        self.assertEqual(self.control.mission_state()["status"], "aborted")
        self.assert_neutral()

    def test_shared_mixer_motor_selection_and_budget(self):
        self.running()
        for _ in range(7):
            self.tick(motors="u92", budget_amps=3, u92_trim=15, total_pwm=10)
        self.assertEqual(self.control.target, (0, 0))
        left, right = self.control.u92_target
        self.assertGreater(left, right)
        self.assertGreater(right, 0)
        self.assertLessEqual(left + right, 25)

    def test_evidence_is_persisted_without_holding_propulsion_lock(self):
        self.control.mission_evidence_dir = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.running(journal=True)
        self.control.stop()
        flush_evidence(self.control)
        filename = self.control.mission_state()["evidence"]
        with (self.control.mission_evidence_dir / filename).open(encoding="utf-8") as stream:
            records = list(read_records(stream))
        self.assertEqual(records[0].data["event"], "mission_start")
        self.assertEqual(records[-1].data["outputs"], {"minn_kota": [0, 0], "u92": [0, 0]})
        self.assertTrue(any(r.data.get("event") == "operator_intervention" for r in records))

    def test_evidence_failure_prevents_motion(self):
        path = Path(self.enterContext(tempfile.TemporaryDirectory())) / "file"
        path.touch()
        self.control.mission_evidence_dir = path
        self.arm_simulation()
        run = self.control.mission_start({}, self.lease)
        self.control.mission_heartbeat(run["heartbeat_token"])
        flush_evidence(self.control)
        self.assertEqual(self.control.mission_state()["status"], "aborted")
        self.assert_neutral()

    def test_pilot_worker_completes_the_course_from_gazebo_files(self):
        directory = self.enterContext(tempfile.TemporaryDirectory())
        course = load_course()
        camera = SimPerception(0, practice_markers(radius=course.raw["buoy_radius_m"]), revision="test")
        files = FakeGazeboFiles(directory, camera)
        self.control.simulator = FakeGazebo(clock=lambda: self.now, imu_dir=files.imu_dir, map_path=files.map_path)
        self.arm_simulation()
        start = files.pose
        token = self.control.mission_start({}, self.lease)["heartbeat_token"]
        self.control.mission_heartbeat(token)
        files.step(self.now, (0, 0))
        elapsed = 0

        def advance(_delay):
            nonlocal elapsed
            for _ in range(2):
                elapsed += 0.05
                self.now += 0.05
                self.drive()
                self.control.mission_heartbeat(token)
                lease, target = self.control.serial_target()
                self.control.serial_feedback(lease, True, target)
                self.control.u92_feedback(True, self.control.u92_target)
                combined = tuple(max(-255, min(255, mk + u92))
                                 for mk, u92 in zip(self.control.applied, self.control.u92_applied))
                files.step(self.now, combined)

        done = SimpleNamespace(is_set=lambda: not self.control._mission_active or elapsed > 450, wait=advance)
        run_local_mission(self.control, done, None, None)
        state = self.control.mission_state()
        self.assertEqual(state["status"], "complete", state)
        pose = files.pose
        self.assertLess(((pose.x - start.x)**2 + (pose.y - start.y)**2)**0.5, 1.25)
        self.assert_neutral()
        sources = {ref.get("source") for record in self.control.local_mission.mission.records
                   if record.kind == "mission_command" for ref in record.data["inputs"]}
        self.assertTrue({"gazebo-mixer", "zed1", "course-camera"} <= sources, sources)

    def test_simulation_mission_never_reads_boat_sensors(self):
        from roboat.autonomy.pilot_mission import mission_inputs
        self.control.simulator = FakeGazebo(imu_dir=Path("gazebo-imu"), map_path=Path("gazebo-map.jsonl"))
        self.assertEqual(mission_inputs(self.control, Path("boat-imu"), Path("boat-map.jsonl")),
                         (Path("gazebo-imu"), Path("gazebo-map.jsonl")))
        self.control.simulator = FakeGazebo(setting="off")
        self.assertEqual(mission_inputs(self.control, Path("boat-imu"), Path("boat-map.jsonl")), (None, None))
        self.control.simulated = False
        self.assertEqual(mission_inputs(self.control, Path("boat-imu"), Path("boat-map.jsonl")),
                         (Path("boat-imu"), Path("boat-map.jsonl")))

    def test_gps_practice_worker_does_not_read_navigation_during_mission(self):
        self.running()
        self.control.simulated = False  # Exercise the real-mode reader branch without starting any link.
        done = threading.Event()
        with patch.object(done, "wait", side_effect=lambda _delay: done.set()):
            server.run_autopilot(self.control, done, None, None)
        self.assertIsNone(self.control.nav_fix)


class MissionHttpTests(unittest.TestCase):
    def setUp(self):
        self.control = server.Control(100, True, pilot_password="fake-password", simulation_only=True)
        self.listener = self.enterContext(server.PilotServer(("127.0.0.1", 0), self.control, {}))
        worker = threading.Thread(target=self.listener.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True)
        worker.start()
        self.addCleanup(worker.join)
        self.addCleanup(self.listener.shutdown)
        self.origin = f"http://127.0.0.1:{self.listener.server_port}"

    def request(self, action, body=None, *, method="POST", **overrides):
        headers = {"Content-Type": "application/json", "X-Pilot-Password": "fake-password",
                   "Origin": self.origin, **overrides}
        connection = HTTPConnection("127.0.0.1", self.listener.server_port, timeout=2)
        try:
            connection.request(method, "/api/gcs/mission/" + action,
                               json.dumps(body) if body is not None else None, headers)
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    def test_password_origin_host_lease_and_heartbeat_token(self):
        for action in ("start", "heartbeat", "stop"):
            with self.subTest(action=action):
                body = None if action == "stop" else {}
                self.assertEqual(self.request(action, body, **{"X-Pilot-Password": ""})[0], 401)
                self.assertEqual(self.request(action, body, Origin="https://other.test")[0], 403)
                self.assertEqual(self.request(action, body, Host="other.test")[0], 403)
        self.assertEqual(self.request("state", method="GET", Host="other.test")[0], 403)
        self.assertEqual(self.request("start", {})[0], 409)
        self.assertEqual(self.request("start", {"lat": 1, "lon": 2})[0], 400)
        self.assertEqual(self.request("start", {"gps_free": False})[0], 400)
        with patch.multiple(server, BROWSER_TIMEOUT=5, SERIAL_STALE=5, GOTO_COMMAND_TIMEOUT=5):
            self.control.serial_feedback(None, False, (0, 0))
            lease = self.control.arm()["lease"]
            self.control.serial_feedback(lease, True, (0, 0))
            self.control.drive({"seq": 1, "lease": lease, "forward": 0, "turn": 0, "power": 100})
            status, start = self.request("start", {"gps_free": True}, **{"X-Pilot-Lease": lease})
            self.assertEqual(status, 200, start)
            self.assertEqual(start["mode"], "simulation")
            self.assertEqual(self.request("heartbeat", {"heartbeat_token": "stale-token"})[0], 409)
            self.assertEqual(self.request("heartbeat", {"heartbeat_token": start["heartbeat_token"]})[0], 200)
            self.assertNotIn("heartbeat_token", self.request("state", method="GET")[1])
            status, end = self.request("stop")
            self.assertEqual(status, 200, end)
            self.assertFalse(end["armed"])
            self.assertFalse(end["active"])
