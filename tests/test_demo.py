from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from roboat.core.run_manifest import verify
from roboat.simulation.demo import rehearse


class RehearsalTest(unittest.TestCase):
    def test_rehearsal_archives_both_hosts_without_confirmed_points(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            result = rehearse(root, "offline", "test", 0)
            self.assertTrue(result["navigation_complete"])
            self.assertIsNone(result["confirmed_points"])
            self.assertEqual(result["launch_fixture_score"]["subtotal"], 45)
            self.assertEqual({item["task"] for item in result["timeline"]}, set(range(1, 10)))
            self.assertEqual(verify(root / "offline" / "boat"), 3)
            self.assertEqual(verify(root / "offline" / "dock"), 4)

    def test_gate_fault_prevents_transition_and_still_seals_evidence(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            result = rehearse(root, "offline", "test", 0, gate_case="missing_buoys")
            self.assertFalse(result["navigation_complete"])
            self.assertEqual(result["timeline"][-1]["state"], "stopped_before_next_task")
            self.assertFalse((root / "offline" / "boat" / "slalom.jsonl").exists())
            self.assertEqual(verify(root / "offline" / "boat"), 2)
