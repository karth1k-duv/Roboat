import json
from pathlib import Path
import unittest

from roboat.competition.scoring import score_records
from roboat.simulation.launch_mock import mock_records, practice_score


class LaunchMockTest(unittest.TestCase):
    def setUp(self):
        self.rules = json.loads(Path("config/launch-2025-practice.json").read_text(encoding="utf-8"))

    def test_mock_outcomes_are_only_credited_by_practice_command(self):
        records = list(mock_records("run", "test", "reviewed"))
        self.assertEqual(practice_score(records + records, self.rules, "run")["subtotal"], 45)
        self.assertEqual(score_records(records, self.rules, "run")["subtotal"], 0)

    def test_stop_link_loss_and_pending_inspection_never_emit_outcomes(self):
        for case in ("stop", "lost_link", "inspection_pending"):
            with self.subTest(case=case):
                records = list(mock_records("run", "test", case))
                self.assertEqual(records[-1].data["reason"], case)
                self.assertFalse(records[-1].data["hardware_connected"])
                self.assertEqual(practice_score(records, self.rules, "run")["subtotal"], 0)
