from dataclasses import replace
import json
import math
from pathlib import Path
import random
import tempfile
import unittest

from roboat.core.records import Record
from roboat.localization import matrix
from roboat.localization.ekf import EkfConfig, LocalEKF, ThrustSpeedConfig, buoy_model, predict_model
from roboat.localization.pose import wrap_angle


# The filter checks use fixed noise settings so tuning config/ekf.json cannot weaken them.
CONFIG = EkfConfig(
    initial_position_sigma_m=0.20, initial_heading_sigma_rad=0.08, initial_surge_sigma_mps=0.20,
    initial_bias_sigma_radps=0.04, position_walk_m_per_sqrt_s=0.035, gyro_noise_rad_per_sqrt_s=0.016,
    surge_walk_mps_per_sqrt_s=0.12, bias_walk_radps_per_sqrt_s=0.003, buoy_range_sigma_m=0.25,
    buoy_bearing_sigma_rad=0.06, heading_sigma_rad=0.10, speed_sigma_mps=0.15, buoy_gate_chi2=13.815510558,
    heading_gate_chi2=10.827566171, speed_gate_chi2=10.827566171, min_buoy_range_m=0.15, max_predict_step_s=0.25,
    max_prediction_age_s=0.25, max_position_correction_age_s=12.0, max_position_sigma_m=2.0,
    max_heading_sigma_rad=0.5,
)
# A fixed lagged table with a deadband keeps these filter checks independent of the editable file.
THRUST = ThrustSpeedConfig(1.2, ((-1., -1.), (-0.2, 0.), (0., 0.), (0.2, 0.), (0.5, 0.85), (1., 2.1)))


def boat_coordinates(state, landmark):
    x, y, heading = state[:3]
    dx, dy = landmark[0] - x, landmark[1] - y
    return dx * math.sin(heading) - dy * math.cos(heading), dx * math.cos(heading) + dy * math.sin(heading)


def truth_step(truth, yaw_rate, target_speed, dt):
    """Integrate truth separately with trapezoidal velocity over four substeps."""
    x, y, heading, speed, bias = truth
    step = dt / 4
    for _ in range(4):
        yaw = heading + yaw_rate * step
        next_speed = target_speed + (speed - target_speed) * math.exp(-step / THRUST.speed_time_constant_s)
        x += step * (speed * math.cos(heading) + next_speed * math.cos(yaw)) / 2
        y += step * (speed * math.sin(heading) + next_speed * math.sin(yaw)) / 2
        heading, speed = yaw, next_speed
    return x, y, wrap_angle(heading), speed, bias


class EkfTests(unittest.TestCase):
    def check_jacobian(self, model, state, angles):
        _, analytic = model(state)
        epsilon = 1e-6
        for column in range(len(state)):
            low, high = list(state), list(state)
            low[column] -= epsilon
            high[column] += epsilon
            outputs = zip(model(tuple(low))[0], model(tuple(high))[0])
            for row, (before, after) in enumerate(outputs):
                difference = after - before
                if row in angles:
                    difference = wrap_angle(difference)
                self.assertAlmostEqual(analytic[row][column], difference / (2 * epsilon), places=7)

    def test_jacobians_against_central_differences(self):
        for state in ((1.2, -0.6, math.pi - 0.00001, -0.7, 0.03), (0., 0., 0., 1.1, -0.02)):
            self.check_jacobian(lambda value: predict_model(value, 0.22, 1.5, 0.17, 1.4), state, {2})
            for landmark in ((-3., 0.), (4.8, 2.4), (0.3, -6.)):
                self.check_jacobian(lambda value: buoy_model(value, landmark, 0.15), state, {1})

    def test_repository_files_load_and_inverse_thrust_round_trips(self):
        bundled = ThrustSpeedConfig.load()
        self.assertEqual(bundled.calibration, "placeholder_simulation_only")
        self.assertIsInstance(EkfConfig.load(), EkfConfig)
        for thrust in (-1, -0.7, -0.01, 0, 0.05, 0.36, 0.62, 1):
            self.assertAlmostEqual(bundled.thrust_for_surge(bundled.target_surge_mps(thrust)), thrust)
        # A deadband inverts to its edge, so a small requested speed still moves the boat.
        self.assertAlmostEqual(THRUST.thrust_for_surge(0.01), 0.2 + 0.3 * 0.01 / 0.85)
        self.assertAlmostEqual(THRUST.thrust_for_surge(-0.5), -0.6)
        self.assertEqual((THRUST.thrust_for_surge(9), THRUST.thrust_for_surge(-9), THRUST.thrust_for_surge(0)),
                         (1.0, -1.0, 0.0))
        with self.assertRaises(ValueError):
            replace(THRUST, calibration="guess")

    def test_snapshot_restore_replays_identically(self):
        ekf = LocalEKF(CONFIG, THRUST)
        ekf.initialize(0.)
        ekf.predict(0.1, 0.2, 0.5)
        saved = ekf.snapshot()
        ekf.predict(0.2, 0.2, 0.5)
        self.assertTrue(ekf.update_buoy(0.2, starboard_m=-1., ahead_m=5., landmark_m=(5., 1.)))
        first = ekf.estimate(0.2)
        ekf.restore(saved)
        self.assertEqual(ekf.capture_seconds, 0.1)
        ekf.predict(0.2, 0.2, 0.5)
        ekf.update_buoy(0.2, starboard_m=-1., ahead_m=5., landmark_m=(5., 1.))
        self.assertEqual(ekf.estimate(0.2), first)

    def test_config_validation_and_thrust_lag(self):
        self.assertAlmostEqual(THRUST.target_surge_mps(0.35), 0.425)
        self.assertEqual(THRUST.target_surge_mps(-1), -1.0)
        self.assertEqual(THRUST.target_surge_mps(1), 2.1)
        for command in (True, 1.01, float("nan")):
            with self.assertRaises(ValueError):
                THRUST.target_surge_mps(command)
        for bad in (0, -1, True, float("inf"), 1e-220):
            with self.assertRaises(ValueError):
                replace(CONFIG, buoy_range_sigma_m=bad)
        with self.assertRaises(ValueError):
            replace(THRUST, points=((-1, -1), (0, 0), (0, 0), (1, 1)))
        with self.assertRaises(ValueError):
            replace(THRUST, points=((-1, -1), (0, 0), (0.5, 1.), (1, 0.9)))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            for data in ({}, {"version": True}, {"version": 1}, {"version": 1, "points": [{}]}):
                path.write_text(json.dumps(data), encoding="utf-8")
                for config in (EkfConfig, ThrustSpeedConfig):
                    with self.assertRaises(ValueError):
                        config.load(path)

        ekf = LocalEKF(CONFIG, THRUST)
        ekf.initialize(0.)
        ekf.predict(0.125, 0., -1.)
        estimate = ekf.estimate(0.125)
        expected = math.exp(-0.125 / THRUST.speed_time_constant_s) - 1
        self.assertAlmostEqual(estimate.state[3], expected)
        self.assertAlmostEqual(estimate.state[0], -0.125 - THRUST.speed_time_constant_s * expected)
        self.assertEqual(estimate.state[1], 0.)

    def test_turning_track_converges_and_estimates_bias_from_buoys(self):
        rng = random.Random(6203)
        ekf = LocalEKF(CONFIG, THRUST)
        ekf.initialize(0.)
        truth = (0., 0., 0., 0., 0.052)
        landmarks = [(6., 3.), (2., -7.), (-5., 3.)]
        accepted = 0
        dt = 0.05
        for tick in range(1, 601):
            stamp = tick * dt
            thrust = 0.5 if tick < 340 else 0.75
            rate = 0.32 * math.sin(stamp * 0.5) + 0.19
            truth = truth_step(truth, rate, THRUST.target_surge_mps(thrust), dt)
            ekf.predict(stamp, rate + truth[4] + rng.gauss(0., 0.024), thrust)
            if tick % 10 == 0:
                landmark = landmarks[(tick // 10) % len(landmarks)]
                right, ahead = boat_coordinates(truth, landmark)
                distance = math.hypot(right, ahead) + rng.gauss(0., 0.10)
                bearing = math.atan2(-right, ahead) + rng.gauss(0., 0.022)
                accepted += ekf.update_buoy(stamp, starboard_m=-distance * math.sin(bearing),
                                           ahead_m=distance * math.cos(bearing), landmark_m=landmark)
        estimate = ekf.estimate(stamp)
        self.assertGreaterEqual(accepted, 58)
        self.assertTrue(estimate.valid)
        self.assertLess(math.dist(estimate.state[:2], truth[:2]), 0.22)
        self.assertLess(abs(wrap_angle(estimate.state[2] - truth[2])), 0.055)
        self.assertLess(abs(estimate.state[3] - truth[3]), 0.13)
        self.assertLess(abs(estimate.state[4] - truth[4]), 0.012)

    def test_far_buoys_correct_only_the_bearing(self):
        for bad in (0.1, float("nan")):
            with self.assertRaises(ValueError):
                replace(CONFIG, max_buoy_range_m=bad)
        far, near = LocalEKF(replace(CONFIG, max_buoy_range_m=12.), THRUST), LocalEKF(CONFIG, THRUST)
        for ekf in (far, near):
            ekf.initialize(0.)
            # Dead ahead at the mapped bearing but a meter long.
            self.assertTrue(ekf.update_buoy(0., starboard_m=0., ahead_m=16., landmark_m=(15., 0.)))
        self.assertEqual(far.estimate(0.).state[0], 0.)
        self.assertLess(near.estimate(0.).state[0], -0.05)

    def test_outliers_and_degenerate_buoys_leave_state_unchanged(self):
        ekf = LocalEKF(CONFIG, THRUST)
        ekf.initialize(10.)
        before = ekf.estimate(10.)
        self.assertFalse(ekf.update_buoy(10., starboard_m=80., ahead_m=9., landmark_m=(9., 0.)))
        self.assertFalse(ekf.update_buoy(10., starboard_m=0., ahead_m=1., landmark_m=(0., 0.)))
        self.assertFalse(ekf.update_buoy(10., starboard_m=0., ahead_m=0., landmark_m=(1., 0.)))
        self.assertFalse(ekf.update_heading(10., 2.))
        self.assertFalse(ekf.update_speed(10., 8.))
        self.assertEqual(ekf.estimate(10.), before)

    def test_wrapping_and_boat_map_record(self):
        ekf = LocalEKF(CONFIG, THRUST)
        ekf.initialize(0.)
        ekf.predict(0.125, (math.pi - 0.02) / 0.125, 0.)
        self.assertTrue(ekf.update_heading(0.125, -math.pi + 0.02))
        self.assertLess(abs(wrap_angle(ekf.estimate(0.125).state[2] - math.pi)), 0.02)
        ekf.predict(0.25, 0.40, 0.)
        self.assertLess(ekf.estimate(0.25).state[2], -3.0)

        ekf.initialize(0.25)
        landmark = (-6., 0.03)
        buoy = {"kind": "buoy", "starboard_m": 0.03, "ahead_m": -6.}
        record = Record("run", "perception", 1, 0.25, "revision", "boat_map", True, {"objects": [buoy]})
        self.assertFalse(ekf.update_boat_map_buoy(replace(record, valid=False), 0, landmark_m=landmark))
        self.assertTrue(ekf.update_boat_map_buoy(record, 0, landmark_m=landmark))
        estimate = ekf.estimate(0.25)
        self.assertLess(estimate.state[2], 0.)
        self.assertLess(abs(estimate.state[2]), 0.01)
        output = json.loads(estimate.to_record(run_id="run", source="local_ekf", sequence=2, revision="rev").to_json())
        self.assertEqual((output["kind"], output["capture_seconds"], output["source"], output["sequence"],
                          output["revision"], output["valid"]), ("local_state", 0.25, "local_ekf", 2, "rev", True))
        self.assertEqual(len(output["data"]["covariance"]), 5)

    def test_freshness_optional_measurements_and_reset(self):
        ekf = LocalEKF(replace(CONFIG, max_position_correction_age_s=0.5), THRUST)
        self.assertIsNone(ekf.estimate(0.))
        ekf.initialize(0.)
        self.assertIsNone(ekf.estimate(0.).correction_age_s)
        self.assertFalse(ekf.estimate(0.3).valid)
        with self.assertRaises(ValueError):
            ekf.predict(0.3, 0., 0.)
        for stamp in (0.25, 0.5, 0.75):
            ekf.predict(stamp, 0., 0.)
        self.assertFalse(ekf.update_heading(0.5, 0.))
        self.assertFalse(ekf.update_speed(1., 0.))
        self.assertTrue(ekf.update_speed(0.75, 0.2))
        self.assertTrue(ekf.update_heading(0.75, 0.14))
        estimate = ekf.estimate(0.75)
        self.assertGreater(estimate.state[3], 0.)
        self.assertGreater(estimate.state[2], 0.)
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.correction_age_s, 0.)
        self.assertIsNone(estimate.position_correction_age_s)
        self.assertTrue(ekf.update_buoy(0.75, starboard_m=0., ahead_m=5., landmark_m=(5., 0.)))
        self.assertTrue(ekf.estimate(0.75).valid)
        self.assertEqual(ekf.estimate(0.875).position_correction_age_s, 0.125)
        ekf.reset()
        self.assertIsNone(ekf.estimate(1.))
        ekf.initialize(1.)
        self.assertEqual(ekf.estimate(1.).state, (0.,) * 5)

    def test_covariance_guard_does_not_publish_overflow(self):
        ekf = LocalEKF(replace(CONFIG, initial_position_sigma_m=1.3e154, position_walk_m_per_sqrt_s=1.3e154),
                       THRUST)
        ekf.initialize(0.)
        before = ekf.estimate(0.)
        with self.assertRaises(ArithmeticError):
            ekf.predict(0.25, 0., 0.)
        self.assertEqual(ekf.estimate(0.), before)

    def test_long_run_has_symmetric_positive_definite_covariance(self):
        ekf = LocalEKF(CONFIG, THRUST)
        ekf.initialize(0.)
        for tick in range(1, 12001):
            stamp = tick / 400
            ekf.predict(stamp, 0.81, 0.)
            if tick % 37 == 0:
                heading = wrap_angle(0.8 * stamp)
                right, ahead = boat_coordinates((0., 0., heading), (4., 3.))
                self.assertTrue(ekf.update_buoy(stamp, starboard_m=right, ahead_m=ahead, landmark_m=(4., 3.)))
                self.assertTrue(ekf.update_heading(stamp, heading))
            if tick % 400 == 0:
                estimate = ekf.estimate(stamp)
                covariance = [list(row) for row in estimate.covariance]
                self.assertEqual(covariance, matrix.transpose(covariance))
                matrix.cholesky(covariance)
                self.assertTrue(estimate.valid)


if __name__ == "__main__":
    unittest.main()
