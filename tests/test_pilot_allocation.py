"""Pilot's drive path uses roboat/autonomy/allocation.py with the same PWM as its earlier inline mixer."""

import itertools
import random
import unittest

from roboat.core.drive_math import MAX_BUDGET_AMPS, mix
from server import Control


def legacy_targets(forward, turn, power, limits, caps):
    """The inline mixing Control._apply_drive used before it called allocate() (base 521186b)."""
    total_pwm, budget_amps, trim, u92_trim, motors = limits
    max_power, max_total_pwm, max_budget_amps = caps
    budget = min(budget_amps, max_budget_amps)
    limits = (min(power, max_power), min(total_pwm, max_total_pwm), budget)
    if motors == "split":
        target = mix(0, turn, *limits, trim)
        u92_target = mix(forward, 0, *limits, u92_trim)
    else:
        target = mix(forward, turn, *limits, trim) if motors != "u92" else (0, 0)
        u92_target = mix(forward, turn, *limits, u92_trim) if motors != "minn_kota" else (0, 0)
    return target, u92_target, budget


AXES = (-1, -0.73, -0.5, -0.1, -0.03, 0, 0.05, 0.1, 0.11, 0.333, 0.5, 0.999, 1)
MOTORS = ("all", "minn_kota", "u92", "split")
TRIMS = (-30, -7, 0, 1, 12, 30)


def armed_control(max_power=100, max_total_pwm=None, budget_amps=MAX_BUDGET_AMPS):
    control = Control(max_power, True, max_total_pwm, budget_amps, pilot_password="test-Password")
    control.serial_feedback(None, False, (0, 0))
    lease = control.arm()["lease"]
    control.serial_feedback(lease, True, (0, 0))
    return control, lease


class PilotAllocationTest(unittest.TestCase):
    def check(self, control, forward, turn, power, limits):
        control.drive_limits = limits
        control._apply_drive(forward, turn, power)
        caps = (control.max_power, control.max_total_pwm, control.max_budget_amps)
        expected = legacy_targets(forward, turn, power, limits, caps)
        self.assertEqual((control.target, control.u92_target, control.budget_amps), expected,
                         (forward, turn, power, limits, caps))

    def test_every_motor_set_and_axis_matches_the_inline_mixer(self):
        for caps in ((100, None, MAX_BUDGET_AMPS), (40, 55, 9.5), (100, 200, 3)):
            control, _ = armed_control(*caps)
            for forward, turn, motors in itertools.product(AXES, AXES, MOTORS):
                for power, limits in ((100, (200, MAX_BUDGET_AMPS, 0, 0, motors)),
                                      (15, (37, 17.5, -7, 12, motors)),
                                      (63, (120, 3, 30, -30, motors)),
                                      (0, (200, MAX_BUDGET_AMPS, 0, 0, motors))):
                    self.check(control, forward, turn, power, limits)

    def test_random_sweep_of_trims_budgets_and_limits(self):
        rng = random.Random(521186)
        control, _ = armed_control()
        for _ in range(20000):
            control.max_power = rng.choice((100, 75, 40, 1))
            control.max_total_pwm = rng.choice((200, 150, 55, 0))
            control.max_budget_amps = rng.choice((MAX_BUDGET_AMPS, 25.0, 9.5, 0))
            forward = rng.choice((rng.uniform(-1, 1), rng.choice(AXES)))
            turn = rng.choice((rng.uniform(-1, 1), rng.choice(AXES)))
            limits = (rng.randint(0, 200), rng.choice((rng.uniform(0, MAX_BUDGET_AMPS), rng.randint(0, 60))),
                      rng.choice(TRIMS + (rng.randint(-30, 30),)), rng.choice(TRIMS + (rng.randint(-30, 30),)),
                      rng.choice(MOTORS))
            self.check(control, forward, turn, rng.randint(0, 100), limits)

    def test_drive_packets_reach_the_same_pwm(self):
        """Manual, Xbox and keyboard all send drive packets through Control.drive."""
        rng = random.Random(7)
        control, lease = armed_control(80, 150, 30)
        for sequence in range(1, 2001):
            body = {"lease": lease, "seq": sequence, "forward": rng.choice(AXES), "turn": rng.choice(AXES),
                    "power": rng.randint(0, 100), "total_pwm": rng.randint(0, 200),
                    "budget_amps": rng.choice((0, 3, 17.5, MAX_BUDGET_AMPS)), "trim": rng.choice(TRIMS),
                    "u92_trim": rng.choice(TRIMS), "motors": rng.choice(MOTORS)}
            if sequence % 7 == 0:
                body["forward"] = body["turn"] = 0  # A neutral packet keeps the link from pausing.
            state = control.drive(body)
            limits = (body["total_pwm"], body["budget_amps"], body["trim"], body["u92_trim"], body["motors"])
            target, u92_target, _ = legacy_targets(body["forward"], body["turn"], body["power"], limits,
                                                   (80, 150, 30))
            self.assertEqual((state["requested_left_pwm"], state["requested_right_pwm"]), target, body)
            self.assertEqual((state["requested_u92_left_pwm"], state["requested_u92_right_pwm"]), u92_target, body)
            control.serial_feedback(lease, True, control.target)

    def test_stop_and_lease_loss_still_return_neutral(self):
        control, lease = armed_control()
        control.drive({"lease": lease, "seq": 1, "forward": 1, "turn": 0.4, "power": 60, "motors": "split"})
        self.assertNotEqual((control.target, control.u92_target), ((0, 0), (0, 0)))
        control.stop()
        self.assertEqual((control.target, control.u92_target), ((0, 0), (0, 0)))


if __name__ == "__main__":
    unittest.main()
