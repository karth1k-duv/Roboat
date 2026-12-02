import unittest

from roboat.core.records import Record
from roboat.propulsion.analysis import analyze


class PropulsionAnalysisTest(unittest.TestCase):
    def row(self, time, kind, valid=True, **data):
        return Record("bench", kind, int(time * 10), time, "test", kind, valid, data)

    def test_speed_uses_valid_receiver_samples_and_breaks_at_gaps(self):
        rows = [self.row(second, "gps", ground_speed_mps=3) for second in range(4)]
        rows.extend([
            self.row(4, "gps", False, ground_speed_mps=50),
            self.row(8, "gps", ground_speed_mps=4),
            self.row(8.1, "imu", yaw_rate_dps=-7),
            self.row(8.2, "imu", yaw_rate_dps=-3),
        ])
        report = analyze(reversed(rows))
        self.assertEqual(report["metrics"]["peak_speed_mps"], 4)
        self.assertEqual(report["metrics"]["sustained_speed_mps"], 3)
        self.assertEqual(report["metrics"]["peak_acceleration_mps2"], 0)
        self.assertEqual(report["metrics"]["peak_yaw_rate_dps"], 7)
        self.assertAlmostEqual(report["metrics"]["integrated_sensor_yaw_deg"], -0.5)
        self.assertIn({"t": 8, "value": None}, report["series"]["speed"])
        self.assertEqual(report["quality"]["gps"], {"valid": 5, "total": 6})

    def test_power_requires_paired_samples_and_tracks_each_asset(self):
        rows = [
            self.row(0, "measurements", asset_id="battery-a", provenance="measured",
                     voltage_v=12, current_a=5),
            self.row(1, "measurements", asset_id="battery-a", provenance="measured",
                     voltage_v=12, current_a=5),
            self.row(3, "measurements", asset_id="battery-a", provenance="measured",
                     voltage_v=12, current_a=5),
            self.row(0, "measurements", asset_id="battery-b", provenance="measured", current_a=4),
            self.row(0, "measurements", asset_id="estimate", provenance="estimated",
                     voltage_v=12, current_a=20),
        ]
        first, second, third = analyze(rows)["electrical_and_rpm"]
        self.assertEqual(first["average_power_w"], 60)
        self.assertAlmostEqual(first["energy_wh"], 60 / 3600)
        self.assertEqual(second["peak_current_a"], 4)
        self.assertIsNone(second["energy_wh"])
        self.assertEqual(third["provenance"], "estimated")

    def test_stop_aligns_to_host_target_time_and_interpolates_initial_speed(self):
        rows = [
            self.row(0, "motor", requested_left_pwm=20, requested_right_pwm=20),
            self.row(0.4, "motor", requested_left_pwm=0, requested_right_pwm=0, status_received_seconds=0.5),
            self.row(0, "gps", ground_speed_mps=2),
            self.row(1, "gps", ground_speed_mps=0),
            self.row(2, "gps", ground_speed_mps=0),
        ]
        metrics = analyze(rows)["metrics"]
        self.assertEqual(metrics["estimated_stop_time_s"], 0.5)
        self.assertEqual(metrics["estimated_stop_distance_m"], 0.25)

    def test_stopping_metrics_require_continuous_valid_samples(self):
        rows = [
            self.row(0, "motor", requested_left_pwm=40, requested_right_pwm=40),
            self.row(1, "motor", requested_left_pwm=0, requested_right_pwm=0),
            self.row(1, "gps", ground_speed_mps=2),
            self.row(2, "gps", ground_speed_mps=0.1),
            self.row(3, "gps", ground_speed_mps=0.1),
        ]
        metrics = analyze(rows)["metrics"]
        self.assertEqual(metrics["estimated_stop_time_s"], 1)
        self.assertAlmostEqual(metrics["estimated_stop_distance_m"], 1.05)
        rows.insert(-1, self.row(2.5, "gps", False))
        self.assertIsNone(analyze(rows)["metrics"]["estimated_stop_time_s"])


if __name__ == "__main__":
    unittest.main()
