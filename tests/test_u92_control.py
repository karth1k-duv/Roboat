import subprocess
from pathlib import Path
import sys
import unittest

from roboat.simulation.u92_control import U92ControlFixture


class U92ControlFixtureTests(unittest.TestCase):
    def test_step_uses_mix_and_is_labeled_simulation(self):
        fixture = U92ControlFixture()
        fixture.start()
        result = fixture.step(0.0, 0.5, 0.0)
        self.assertEqual(result["output_label"], "simulated normalized U92 percent")
        self.assertEqual(result["thrust_percent"], [49.8, 49.8])
        self.assertFalse(result["hardware_output"])

    def test_stop_and_restart_begin_neutral(self):
        fixture = U92ControlFixture()
        fixture.start()
        fixture.step(0, 1, 0)
        stopped = fixture.stop()
        self.assertEqual(stopped["thrust_percent"], [0, 0])
        with self.assertRaises(RuntimeError):
            fixture.step(1, 1)
        restarted = fixture.start()
        self.assertEqual(restarted["state"], "neutral")
        self.assertEqual(restarted["thrust_percent"], [0, 0])
        self.assertEqual(fixture.tick(0)["state"], "neutral")

    def test_timeout_forces_neutral_and_stops_session(self):
        fixture = U92ControlFixture(timeout_seconds=0.3)
        fixture.start()
        fixture.step(2, 1, 0)
        self.assertEqual(fixture.tick(2.299)["state"], "holding")
        result = fixture.tick(2.3)
        self.assertEqual(result["state"], "timeout_stop")
        self.assertEqual(result["thrust_percent"], [0, 0])
        self.assertFalse(fixture.active)

    def test_cli_help_explains_offline_boundary_and_examples(self):
        result = subprocess.run(
            [sys.executable, "-m", "roboat.simulation.u92_control", "--help"],
            check=True, capture_output=True, text=True, cwd=Path(__file__).resolve().parents[1],
        )
        self.assertIn("no serial, board pins, or ESC pulse output", result.stdout)
        self.assertIn("--timeout", result.stdout)
        self.assertIn("--duration", result.stdout)

    def test_late_command_cannot_restart_timed_out_session(self):
        fixture = U92ControlFixture(timeout_seconds=0.25)
        fixture.start()
        fixture.step(0, 1)
        self.assertEqual(fixture.step(0.25, -1)["state"], "timeout_stop")
        self.assertFalse(fixture.active)
        with self.assertRaises(RuntimeError):
            fixture.step(0.26, -1)


if __name__ == "__main__":
    unittest.main()
