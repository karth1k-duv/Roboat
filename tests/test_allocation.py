"""Body-velocity requests, the single allocation layer and the filtered heading controller."""

import math
import random
import unittest

from roboat.autonomy.allocation import AllocationModel, BodyVelocity, allocate, allocate_velocity, default_model
from roboat.autonomy.goto import Guidance, GuidanceGains
from roboat.core.drive_math import mix
from roboat.localization.ekf import ThrustSpeedConfig


DEADBAND = ThrustSpeedConfig(0.5, ((-1., -1.), (-0.2, 0.), (0., 0.), (0.2, 0.), (1., 2.)))


class AllocationTests(unittest.TestCase):
    def test_motor_sets_match_pilot_mixing(self):
        for forward, turn in ((0.5, 0.2), (-0.3, 0.6), (1, -1), (0, 0)):
            limits = (80, 150, 40)
            split = allocate(forward, turn, 80, motors="split", max_total_pwm=150, budget_amps=40,
                             trim=5, u92_trim=-5)
            self.assertEqual((split.minn_kota, split.u92), (mix(0, turn, *limits, 5), mix(forward, 0, *limits, -5)))
            both = allocate(forward, turn, 80, max_total_pwm=150, budget_amps=40)
            self.assertEqual(both.minn_kota, both.u92)
            self.assertEqual(allocate(forward, turn, 80, motors="u92").minn_kota, (0, 0))
            self.assertEqual(allocate(forward, turn, 80, motors="minn_kota").u92, (0, 0))
        with self.assertRaises(ValueError):
            allocate(0, 0, 100, motors="bow")

    def test_velocity_round_trip_sign_and_deadbands(self):
        model = default_model()
        for forward, turn in ((0.36, 0.1), (-0.5, -0.25), (0, 0.4), (1, -1)):
            velocity = model.velocity(forward, turn)
            back = model.fractions(velocity)
            self.assertAlmostEqual(back[0], forward)
            self.assertAlmostEqual(back[1], turn)
        # A positive turn drives the left motor harder: a starboard, clockwise, negative-REP-103 yaw.
        self.assertLess(model.velocity(0, 0.5).yaw_rate_radps, 0)
        self.assertEqual(model.fractions(BodyVelocity(9, -99)), (1.0, 1.0))
        compensated = AllocationModel(DEADBAND, 1.0, forward_deadband=0.05, turn_deadband=0.1)
        self.assertAlmostEqual(compensated.fractions(BodyVelocity(0.1, 0))[0], 0.2 + 0.8 * 0.05)
        self.assertEqual(compensated.fractions(BodyVelocity(0, -0.05)), (0.0, 0.0))
        left, right = allocate_velocity(BodyVelocity(0.9, 0), 100, model=model, motors="minn_kota").minn_kota
        self.assertEqual(left, right)
        self.assertGreater(left, 0)
        with self.assertRaises(ValueError):
            BodyVelocity(float("nan"), 0)
        with self.assertRaises(ValueError):
            AllocationModel(DEADBAND, 0)


class GuidanceTests(unittest.TestCase):
    def test_steer_reports_its_body_velocity(self):
        guidance = Guidance(None, 0.5)
        command = guidance.steer(30, 0, 0.5, 0.1)
        self.assertGreater(command.left, command.right)
        self.assertLess(command.yaw_rate_radps, 0)
        self.assertGreaterEqual(command.surge_mps, 0)
        forward, turn = guidance.allocation.fractions(BodyVelocity(command.surge_mps, command.yaw_rate_radps))
        self.assertAlmostEqual((command.left + command.right) / 2, forward)

    def test_derivative_acts_on_a_low_passed_error(self):
        rng = random.Random(3)
        noise = [rng.gauss(0, 4) for _ in range(200)]

        def turns(filter_s):
            guidance = Guidance(None, 1.0, gains=GuidanceGains(heading_ki=0, derivative_filter_s=filter_s))
            values = []
            for sample in noise:
                values.append(guidance.steer(10, sample, 2.0, 0.05).left)
            return values

        def roughness(values):
            return sum(abs(a - b) for a, b in zip(values, values[1:]))

        self.assertLess(roughness(turns(0.3)), 0.6 * roughness(turns(0)))

    def test_gains_validate(self):
        with self.assertRaises(ValueError):
            GuidanceGains(heading_kp=-1)
        with self.assertRaises(ValueError):
            GuidanceGains.from_mapping({"heading_kp": 1})
        self.assertTrue(math.isfinite(GuidanceGains().heading_kd))


if __name__ == "__main__":
    unittest.main()
