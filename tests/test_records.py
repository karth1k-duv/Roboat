from io import StringIO
import json
from pathlib import Path
import unittest

from roboat.competition.scoring import score_records
from roboat.core.records import Record, read_records, write_record
from roboat.simulation.gate_log import gate_records, summarize


class EvidenceTest(unittest.TestCase):
    def test_recording_round_trip_preserves_missing_measurements(self):
        event = Record("test", "ESP32", 8, 1.2, "abc", "environment", False,
                       {"values": {"water_temperature": None}, "units": {"water_temperature": "deg C"}})
        log = StringIO()
        write_record(log, event)
        log.seek(0)
        self.assertEqual(list(read_records(log)), [event])

    def test_replay_reports_corrupt_line(self):
        event = Record("test", "pilot", 1, 0, "abc", "stop", True, {})
        log = StringIO(event.to_json() + "\n{}\n")
        records = read_records(log)
        self.assertEqual(next(records), event)
        with self.assertRaisesRegex(ValueError, "line 2"):
            next(records)

    def test_practice_subtotal_uses_confirmed_eligible_unique_events(self):
        path = Path(__file__).resolve().parents[1] / "config/competition-2025-practice.json"
        rules = json.loads(path.read_text(encoding="utf-8"))

        def event(event_id, kind, task, *, confirmed=True, run="run"):
            return Record(run, "judge", 1, 20.0, "abc", "judge_event", True,
                          {"event_id": event_id, "event": kind, "task": task, "confirmed": confirmed})

        autonomous = event("a", "task_autonomous", 1)
        records = [
            autonomous, autonomous,
            event("a2", "task_autonomous", 1),
            event("a3", "task_autonomous", 8),
            event("c", "random_color_success", 4, confirmed=False),
            event("d1", "buoy_contact", 2),
            event("d2", "buoy_contact", 2),
            event("w", "waterline_failed", None),
            event("other", "waterline_failed", None, run="other"),
        ]
        result = score_records(records, rules, "run")
        self.assertEqual(result["points"], {"task_autonomous": 10, "buoy_contact": -4, "waterline_failed": -30})
        self.assertEqual(result["subtotal"], -24)

    def test_gate_record_and_replay_preserve_phases_and_revision(self):
        log = StringIO()
        for record in gate_records("practice", "abc"):
            write_record(log, record)
        log.seek(0)
        result = summarize(read_records(log))
        self.assertEqual(result["revision"], "abc")
        self.assertEqual(result["final"]["target_pwm"], [0, 0])
        self.assertEqual([entry["phase"] for entry in result["phases"]],
                         ["acquire", "approach", "crossing", "complete"])
