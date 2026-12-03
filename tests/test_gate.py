import unittest

from gate import GateNavigator, GatePose, GateSimulation
from server import Control, Rejected, mix


class GateTest(unittest.TestCase):
    def test_entire_boat_clears_after_buoys_leave_view(self):
        trial = GateSimulation()
        applied = (0, 0)
        phases = set()
        crossed_on_pose = False
        for tick in range(700):
            applied = mix(*trial.update(tick / 20, applied), 100)
            phases.add(trial.navigator.phase)
            crossed_on_pose |= trial.navigator.phase == "crossing" and not trial.pair_visible
            if not trial.navigator.active:
                break
        self.assertEqual(trial.navigator.phase, "complete", trial.status())
        self.assertTrue({"acquire", "approach", "crossing"} <= phases)
        self.assertTrue(crossed_on_pose)
        self.assertGreater(trial.pose.y, trial.boat_length / 2)
        self.assertEqual(applied, (0, 0))

    def test_missing_pair_stops_before_crossing(self):
        navigator = GateNavigator(3.5, 3.4, 1)
        pose = GatePose(0, -5, 0)
        self.assertEqual(navigator.command(0, pose, True), (0, 0))
        self.assertEqual(navigator.command(0.05, pose, True), (0, 0))
        self.assertGreater(navigator.command(0.10, pose, True)[0], 0)
        self.assertEqual(navigator.command(0.15, pose, False), (0, 0))
        self.assertEqual(navigator.command(0.80, pose, False), (0, 0))
        self.assertEqual(navigator.phase, "aborted")

    def test_position_loss_stops_during_crossing(self):
        navigator = GateNavigator(3.5, 3.4, 1)
        pose = GatePose(0, -4, 0)
        for time in (0, 0.05, 0.10):
            navigator.command(time, pose, True)
        self.assertEqual(navigator.phase, "crossing")
        self.assertEqual(navigator.command(0.15, None, False), (0, 0))
        self.assertEqual(navigator.phase, "aborted")

    def test_narrow_gate_rejected(self):
        navigator = GateNavigator(1.25, 3.4, 1)
        self.assertEqual(navigator.command(0, GatePose(0, -8, 0), True), (0, 0))
        self.assertEqual(navigator.phase, "aborted")

    def test_hardware_mode_rejects_gate_start(self):
        control = Control(100, simulated=False, pilot_password="test-Password")
        control.serial_feedback(None, False, (0, 0))
        with self.assertRaises(Rejected):
            control.arm(gate=True)
        self.assertEqual(control.serial_target(), (None, (0, 0)))

    def test_gate_and_manual_never_share_control(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        control.serial_feedback(None, False, (0, 0))
        lease = control.arm(gate=True)["lease"]
        with self.assertRaises(Rejected):
            control.arm()
        state = control.drive({"lease": lease, "seq": 1, "forward": 1, "turn": 0, "power": 100})
        self.assertEqual(state["gate"]["phase"], "aborted")
        self.assertFalse(state["armed"])
        self.assertEqual(control.serial_target(), (None, (0, 0)))

    def test_motor_balance_lowers_only_the_chosen_side(self):
        self.assertEqual(mix(1, 0, 100), (255, 255))
        self.assertEqual(mix(1, 0, 100, trim=10), (255, 229))
        self.assertEqual(mix(1, 0, 100, trim=-20), (204, 255))
        self.assertEqual(mix(-1, 0, 100, trim=10), (-255, -229))

    def test_drive_rejects_out_of_range_balance(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        control.serial_feedback(None, False, (0, 0))
        lease = control.arm()["lease"]
        for trim in (31, -31, 1.5, "5"):
            with self.subTest(trim=trim), self.assertRaises(Rejected):
                control.drive({"lease": lease, "seq": 1, "forward": 1, "turn": 0, "power": 100, "trim": trim})
        state = control.drive({"lease": lease, "seq": 1, "forward": 1, "turn": 0, "power": 50, "trim": 20})
        self.assertLess(state["requested_right_pwm"], state["requested_left_pwm"])

    def test_manual_drive_moves_the_simulated_boat(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        control.serial_feedback(None, False, (0, 0))
        lease = control.arm()["lease"]
        control.serial_feedback(lease, True, (0, 0))
        start = control.status()["gate"]
        self.assertEqual(start["phase"], "manual")
        control.drive({"lease": lease, "seq": 1, "forward": 1, "turn": 0, "power": 100})
        for _ in range(10):
            _, target = control.serial_target()
            control.serial_feedback(lease, True, target)
            control.free_drive.last_update -= 0.1  # Ten 0.1 s ticks without sleeping.
        moved = control.status()["gate"]
        self.assertGreater(moved["y"], start["y"] + 0.5)
        self.assertEqual(moved["phase"], "manual")
        self.assertTrue(control.status()["armed"])

    def test_realtime_has_no_simulated_boat(self):
        control = Control(100, simulated=False, pilot_password="test-Password")
        control.serial_feedback(None, False, (0, 0))
        lease = control.arm()["lease"]
        control.serial_feedback(lease, True, (0, 0))
        control.drive({"lease": lease, "seq": 1, "forward": 1, "turn": 0, "power": 100})
        control.serial_target()
        self.assertIsNone(control.status()["gate"])

    def test_gate_waits_for_the_first_pilot_update(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        control.serial_feedback(None, False, (0, 0))
        lease = control.arm(gate=True)["lease"]
        control.serial_feedback(lease, True, (0, 0))
        for _ in range(4):
            self.assertEqual(control.serial_target(), (lease, (0, 0)))
        control.drive({"lease": lease, "seq": 1, "forward": 0, "turn": 0, "power": 100})
        for _ in range(3):
            _, target = control.serial_target()
        self.assertGreater(sum(target), 0)


if __name__ == "__main__":
    unittest.main()
