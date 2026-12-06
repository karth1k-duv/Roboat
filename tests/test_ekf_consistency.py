import math
import random
import unittest

from roboat.localization import matrix
from roboat.localization.ekf import LocalEKF
from roboat.localization.pose import wrap_angle
from test_ekf import CONFIG, THRUST, boat_coordinates, truth_step


def chi_square_cdf(statistic, degrees):
    """Exact finite series for the chi-square CDF with even degrees of freedom."""
    half = statistic / 2
    term = math.exp(-half)
    tail = term
    for power in range(1, degrees // 2):
        term *= half / power
        tail += term
    return 1 - tail


def final_nees(seed):
    rng = random.Random(seed)
    ekf = LocalEKF(CONFIG, THRUST)
    ekf.initialize(0.)
    truth = tuple(rng.gauss(0., sigma) for sigma in (
        CONFIG.initial_position_sigma_m, CONFIG.initial_position_sigma_m, CONFIG.initial_heading_sigma_rad,
        CONFIG.initial_surge_sigma_mps, CONFIG.initial_bias_sigma_radps,
    ))
    dt = 0.05
    root_dt = math.sqrt(dt)
    landmarks = ((6., 3.), (4., -5.), (-3., 3.))
    for tick in range(1, 121):
        stamp = tick * dt
        yaw_rate = 0.20 + 0.15 * math.sin(stamp)
        thrust = 0.5 if tick < 90 else 0.2
        ekf.predict(stamp, yaw_rate + truth[4] + rng.gauss(0., CONFIG.gyro_noise_rad_per_sqrt_s / root_dt), thrust)
        x, y, heading, speed, bias = truth_step(truth, yaw_rate, THRUST.target_surge_mps(thrust), dt)
        truth = (x + rng.gauss(0., CONFIG.position_walk_m_per_sqrt_s * root_dt),
                 y + rng.gauss(0., CONFIG.position_walk_m_per_sqrt_s * root_dt), heading,
                 speed + rng.gauss(0., CONFIG.surge_walk_mps_per_sqrt_s * root_dt),
                 bias + rng.gauss(0., CONFIG.bias_walk_radps_per_sqrt_s * root_dt))
        if tick % 8 == 0:
            landmark = landmarks[(tick // 8) % len(landmarks)]
            right, ahead = boat_coordinates(truth, landmark)
            distance = math.hypot(right, ahead) + rng.gauss(0., CONFIG.buoy_range_sigma_m)
            bearing = math.atan2(-right, ahead) + rng.gauss(0., CONFIG.buoy_bearing_sigma_rad)
            ekf.update_buoy(stamp, starboard_m=-distance * math.sin(bearing),
                            ahead_m=distance * math.cos(bearing), landmark_m=landmark)
        if tick % 12 == 0:
            ekf.update_heading(stamp, truth[2] + rng.gauss(0., CONFIG.heading_sigma_rad))
        if tick % 10 == 0:
            ekf.update_speed(stamp, truth[3] + rng.gauss(0., CONFIG.speed_sigma_mps))
    estimate = ekf.estimate(stamp)
    error = [observed - actual for observed, actual in zip(estimate.state, truth)]
    error[2] = wrap_angle(error[2])
    factor = matrix.cholesky([list(row) for row in estimate.covariance])
    solved = matrix.solve_cholesky(factor, error)
    return sum(a * b for a, b in zip(error, solved))


class ConsistencyTests(unittest.TestCase):
    def test_terminal_nees_within_two_sided_95_percent_chi_square_bounds(self):
        runs = 240
        total_nees = sum(final_nees(seed) for seed in range(202700, 202700 + runs))
        cdf = chi_square_cdf(total_nees, 5 * runs)
        self.assertTrue(0.025 <= cdf <= 0.975, f"Mean NEES {total_nees / runs:.3f}, chi-square CDF {cdf:.4f}")


if __name__ == "__main__":
    unittest.main()
