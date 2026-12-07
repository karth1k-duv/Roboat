"""Autonomy, Guidance and EKF tuning sections and how missions consume them."""

from dataclasses import fields, replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from roboat.autonomy.goto import DEFAULT_GAINS, GuidanceGains
from roboat.core.tuning import CONFIG, TuningStore, load_sections
from roboat.localization.ekf import EkfConfig
from roboat.localization.local_state import EstimatorStatus
from roboat.missions.mission_config import load_course
from roboat.missions.runner import Mission
from roboat.missions.tuning import MissionTuning, apply_course_overrides
from mission_harness import yaw_record
from roboat.core.records import Record


def chart(sequence, now, *positions):
    objects = [{"kind": "buoy", "color": color, "starboard_m": x, "ahead_m": y, "range_source": "stereo"}
               for color, x, y in positions]
    return Record("camera-run", "camera", sequence, now, "test", "boat_map", True, {"objects": objects})


class SchemaTests(unittest.TestCase):
    def test_repository_sections_match_their_consumers(self):
        sections = load_sections(CONFIG)
        self.assertTrue({"autonomy", "guidance", "ekf", "perception"} <= sections.keys())
        ekf_file = json.loads((CONFIG / "ekf.json").read_text(encoding="utf-8"))
        names = {field.name for field in fields(EkfConfig)}
        self.assertEqual({key[1:] for key in sections["ekf"].fields}, names)
        self.assertEqual(set(ekf_file) - {"version", "note"}, names)
        self.assertEqual({key[1:] for key in sections["guidance"].fields}, {f.name for f in fields(GuidanceGains)})
        self.assertEqual(GuidanceGains.load(), DEFAULT_GAINS)
        course = json.loads((CONFIG / "autonomy-course.json").read_text(encoding="utf-8"))
        self.assertEqual(sections["autonomy"].defaults["/cruise_thrust"], course["cruise_thrust"])
        self.assertEqual(course["tasks"][7]["task"], "return")  # Schema indices name these tasks.
        self.assertEqual([course["tasks"][i]["task"] for i in (0, 1)], ["gate", "slalom"])

    def test_store_rejects_values_the_mission_would_reject(self):
        with TemporaryDirectory() as folder:
            store = TuningStore(Path(folder) / "tuning.json")
            current = store.load("autonomy")
            current["values"]["/cruise_thrust"] = 0.7  # Above the 0.62 thrust limit.
            with self.assertRaisesRegex(ValueError, "must not exceed"):
                store.save("autonomy", current)
            current = store.load("autonomy")
            current["values"]["/tasks/0/width_m/0"] = 0.2  # Narrower than the hull beam.
            with self.assertRaisesRegex(ValueError, "gate width"):
                store.save("autonomy", current)
            current = store.load("ekf")
            current["values"]["/max_predict_step_s"] = 0.5
            self.assertEqual(store.save("ekf", current)["version"], 1)


class MissionTuningTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(TemporaryDirectory()))
        self.store = TuningStore(self.root / "tuning.json")
        self.clock = 0.0
        self.course = load_course()

    def save(self, section, **values):
        current = self.store.load(section)
        current["values"].update(values)
        self.store.save(section, current)

    def mission(self):
        tuning = MissionTuning(self.store, monotonic=lambda: self.clock)
        return Mission(self.course, "tuned", "test", 0, simulated=True, tuning=tuning)

    def test_live_fields_apply_during_a_mission_and_others_wait_for_the_next(self):
        self.save("autonomy", **{"/buoy_radius_m": 0.25})
        mission = self.mission()
        self.assertEqual(mission.course.raw["buoy_radius_m"], 0.25)
        self.save("autonomy", **{"/cruise_thrust": 0.3, "/buoy_radius_m": 0.3, "/estimator_hold_position_sigma_m": 1.5})
        self.save("guidance", **{"/heading_kp": 1.5, "/yaw_rate_per_turn_radps": 1.2})
        self.save("ekf", **{"/position_walk_m_per_sqrt_s": 0.05})
        self.clock = 2.0
        mission.step(0.1)
        self.assertEqual(mission.course.raw["cruise_thrust"], 0.3)
        self.assertEqual(mission.course.raw["buoy_radius_m"], 0.25)
        self.assertEqual(mission.state.limits.hold_position_sigma_m, 1.5)
        self.assertEqual(mission.guide.gains.heading_kp, 1.5)
        self.assertEqual(mission.allocation.yaw_rate_per_turn_radps, 1.6)
        self.assertEqual(mission.state.ekf.config.position_walk_m_per_sqrt_s, 0.035)
        events = [r.data for r in mission.records if r.data.get("event") == "tuning_applied"]
        self.assertEqual(events[-1]["sections"], ["autonomy", "guidance"])

        following = self.mission()
        self.assertEqual(following.course.raw["buoy_radius_m"], 0.3)
        self.assertEqual(following.allocation.yaw_rate_per_turn_radps, 1.2)
        self.assertEqual(following.state.ekf.config.position_walk_m_per_sqrt_s, 0.05)
        self.assertEqual(following.records[0].data["tuning_versions"], {"autonomy": 2, "guidance": 1, "ekf": 1})

    def test_reverting_a_live_override_restores_the_loaded_course(self):
        raw = {**self.course.raw, "course_id": "lake-survey", "cruise_thrust": 0.33}
        self.course = replace(self.course, raw=raw)
        self.save("autonomy", **{"/cruise_thrust": 0.4, "/tasks/0/clearance_m": 0.5})
        mission = self.mission()
        self.assertEqual(mission.course.raw["cruise_thrust"], 0.4)
        self.assertEqual(mission.course.tasks[0]["clearance_m"], 0.25)  # Task fields need the same course.
        self.store.save("autonomy", {"version": 1, "schema_version": 1}, reset=True)
        self.clock = 2.0
        mission.step(0.1)
        self.assertEqual(mission.course.raw["cruise_thrust"], 0.33)

    def test_live_safety_limits_only_tighten_during_a_mission(self):
        self.save("autonomy", **{"/estimator_hold_position_sigma_m": 1.0, "/estimator_hold_heading_sigma_rad": 0.3,
                                 "/estimator_slow_thrust": 0.15})
        mission = self.mission()
        self.assertEqual((mission.state.limits.hold_position_sigma_m, mission.state.limits.hold_heading_sigma_rad),
                         (1.0, 0.3))
        # Looser values (here a reset to the defaults) wait for the next mission.
        self.store.save("autonomy", {"version": 1, "schema_version": 1}, reset=True)
        self.clock = 2.0
        mission.step(0.1)
        raw = mission.course.raw
        self.assertEqual((raw["estimator_hold_position_sigma_m"], raw["estimator_hold_heading_sigma_rad"],
                          raw["estimator_slow_thrust"]), (1.0, 0.3, 0.15))
        self.assertEqual(mission.state.limits.hold_position_sigma_m, 1.0)
        # Tighter values still apply live.
        self.save("autonomy", **{"/estimator_hold_position_sigma_m": 0.5, "/estimator_slow_thrust": 0.1})
        self.clock = 4.0
        mission.step(0.2)
        self.assertEqual((mission.state.limits.hold_position_sigma_m, raw["estimator_slow_thrust"]), (0.5, 0.1))
        following = self.mission()
        self.assertEqual(following.state.limits.hold_heading_sigma_rad, 0.5)

    def test_deferred_tuning_reads_files_only_in_prefetch(self):
        tuning = MissionTuning(self.store, monotonic=lambda: self.clock, deferred=True)
        mission = Mission(self.course, "deferred", "test", 0, simulated=True, tuning=tuning)
        self.save("guidance", **{"/heading_kp": 1.5})
        self.clock = 2.0
        with patch("roboat.core.tuning.TuningWatcher.poll", side_effect=AssertionError("file read in tick")):
            mission.step(0.1)
        self.assertEqual(mission.guide.gains.heading_kp, DEFAULT_GAINS.heading_kp)
        tuning.prefetch()
        mission.step(0.2)
        self.assertEqual(mission.guide.gains.heading_kp, 1.5)

    def test_hold_limits_never_exceed_the_ekf_validity_limits(self):
        for key, (low, high) in (("/estimator_hold_position_sigma_m", (0.1, 2)),
                                 ("/estimator_hold_heading_sigma_rad", (0.01, 0.5))):
            field = self.store.section("autonomy").fields[key]
            self.assertEqual((field["min"], field["max"]), (low, high))
        raw = {**self.course.raw, "estimator_hold_position_sigma_m": 40.0, "estimator_hold_heading_sigma_rad": 3.0}
        mission = Mission(replace(self.course, raw=raw), "file", "test", 0, simulated=True, tuning=None)
        config = mission.state.ekf.config
        self.assertEqual((mission.state.limits.hold_position_sigma_m, mission.state.limits.hold_heading_sigma_rad),
                         (config.max_position_sigma_m, config.max_heading_sigma_rad))
        self.save("ekf", **{"/max_position_sigma_m": 1.2})
        self.assertEqual(self.mission().state.limits.hold_position_sigma_m, 1.2)

    def test_without_a_store_missions_use_repository_defaults(self):
        mission = Mission(self.course, "plain", "test", 0, simulated=True, tuning=None)
        self.assertEqual(mission.gains, DEFAULT_GAINS)
        self.assertEqual(mission.state.ekf.config, EkfConfig.load())
        self.assertEqual(mission.records[0].data["tuning_versions"], {})

    def test_task_override_paths(self):
        defaults = self.course.raw
        result = apply_course_overrides(defaults, {"/tasks/0/width_m/1": 4.0, "/tasks/7/dock_radius_m": 1.0,
                                                   "/search_spacing_m": 3.0, "/tasks/9/timeout_s": 5}, defaults)
        self.assertEqual(result["tasks"][0]["width_m"], [3.2, 4.0])
        self.assertEqual(defaults["tasks"][0]["width_m"], [3.2, 4.8])
        self.assertEqual((result["tasks"][7]["dock_radius_m"], result["search_spacing_m"]), (1.0, 3.0))


class MissionFaultTests(unittest.TestCase):
    """Fault injection on the mission state machine: every state ends or holds safely."""

    def setUp(self):
        self.course = load_course()

    def mission(self, *, tasks=None, **raw):
        course = replace(self.course, raw={**self.course.raw, **raw,
                                           "tasks": tasks or [self.course.tasks[0]]})
        return Mission(course, "fault", "test", 0, simulated=True, tuning=None)

    def drive(self, mission, seconds, *, maps=True, positions=(("green", -2, 8), ("red", 2, 8))):
        command = None
        for i in range(int(seconds * 10) + 1):
            now = i / 10
            mission.ingest(yaw_record("imu", "test", i, now, 0), now)
            if maps:
                mission.ingest(chart(i, now, *positions), now)
            command = mission.step(now)
            if not mission.active:
                break
        return command

    def test_uncertain_estimate_holds_then_falls_back(self):
        mission = self.mission(estimator_hold_position_sigma_m=0.1, input_hold_timeout_s=1)
        command = self.drive(mission, 0.5)
        self.assertEqual((command.status, command.left, command.right), ("holding", 0, 0))
        self.assertIn("uncertainty", command.reason)
        self.drive(mission, 3)
        self.assertEqual(mission.status, "aborted")
        self.assertIn("stale or uncertain", mission.reason)

    def test_degraded_estimate_caps_thrust(self):
        mission = self.mission(estimator_slow_thrust=0.1)
        self.drive(mission, 1.0)
        degraded = EstimatorStatus(True, False, False, True, 2.5, 0.2, "Local estimate is degraded; slowing.")
        with patch.object(mission.state, "status", return_value=degraded):
            for i in range(11, 60):
                now = i / 10
                mission.ingest(yaw_record("imu", "test", i, now, 0), now)
                mission.ingest(chart(i, now, ("green", -2, 8), ("red", 2, 8)), now)
                command = mission.step(now)
                self.assertLessEqual((command.left + command.right) / 2, 0.1 + 1e-9)
        self.assertEqual(command.reason, degraded.reason)
        self.assertIsNotNone(command.surge_mps)

    def test_search_and_mission_timeouts_end_the_run(self):
        mission = self.mission(search_timeout_s=1)
        self.drive(mission, 3, positions=())
        self.assertEqual((mission.status, mission.reason), ("aborted", "Search timed out."))
        mission = self.mission(mission_timeout_s=10, tasks=[{**self.course.tasks[0], "timeout_s": 60}],
                               search_timeout_s=60)
        self.drive(mission, 11, positions=())
        self.assertEqual((mission.status, mission.reason), ("aborted", "Mission time limit reached."))

    def test_stop_mid_task_is_final(self):
        mission = self.mission()
        self.drive(mission, 2)
        self.assertEqual(mission.task_name, "gate")
        mission.stop(2.1, "Operator STOP.", operator=True)
        command = mission.step(2.2)
        self.assertEqual((command.status, command.left, command.right), ("stopped", 0, 0))
        mission.ingest(yaw_record("imu", "test", 99, 2.2, 0), 2.2)
        self.assertEqual(mission.step(2.3).status, "stopped")
        self.assertTrue(any(r.data.get("event") == "operator_intervention" for r in mission.records))


if __name__ == "__main__":
    unittest.main()
