import io
from pathlib import Path
import unittest

from roboat.simulation.course import course_records, load_course, load_hull, regression_suite, summarize
from roboat.core.records import read_records, write_record


class CourseTest(unittest.TestCase):
    def test_seeded_gate_and_slalom_regression(self):
        hull = load_hull(Path("config/roboat-hull-reported.json"))
        for course in ("gate", "slalom"):
            result = regression_suite(course, 100, 0, hull)
            self.assertEqual(result["failures"], [])
            self.assertEqual(result["outcomes"]["nominal/complete"], 25)
            self.assertEqual(sum(result["outcomes"].values()), 100)

    def test_record_and_replay_preserve_faults_and_neutral_output(self):
        log = io.StringIO()
        for record in course_records("practice", "test", "gate", 4, "invalid_range"):
            write_record(log, record)
        log.seek(0)
        setup, ticks = load_course(read_records(log))
        result = summarize(setup, ticks)
        self.assertEqual(result["outcome"], "aborted")
        self.assertEqual(result["final_pwm"], [0, 0])
        self.assertFalse(ticks[-1]["pose_valid"])
        self.assertEqual(ticks[-1]["objects"], [])

    def test_replay_rejects_a_gap_in_ticks(self):
        records = list(course_records("practice", "test", "gate"))
        with self.assertRaisesRegex(ValueError, "out-of-sequence"):
            load_course(records[:2] + records[3:])
