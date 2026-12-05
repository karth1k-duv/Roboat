import math
import tempfile
import unittest
from pathlib import Path

from roboat.autonomy import compass

UP = (-9.8, 0.0, 0.0)  # ZED 2i HID frame: the accelerometer reads gravity's reaction along -X at rest.


def spin(degrees_total=380, samples=400, offset=(12.0, -30.0, 5.0), scale=(1.0, 1.3, 0.8), clockwise=True):
    rows = []
    for index in range(samples):
        angle = math.radians(degrees_total * index / (samples - 1)) * (1 if clockwise else -1)
        # The horizontal field rotates the opposite way to the boat in the sensor frame.
        field = (20.0, 25.0 * math.cos(-angle), 25.0 * math.sin(-angle))
        mag = [f * s + o for f, s, o in zip(field, scale, offset)]
        yaw_rate = -(degrees_total / (samples - 1)) * 10 * (1 if clockwise else -1)  # gyro: + is counter-clockwise
        rows.append((index * 0.1, mag, UP, yaw_rate))
    return rows


class CompassTest(unittest.TestCase):
    def test_fit_removes_hard_and_soft_iron_and_tracks_turns(self):
        calibration = compass.fit(spin(), 100.0)
        self.assertGreaterEqual(calibration.coverage_deg, 300)
        headings = [calibration.sensor_heading(mag, accel) for _, mag, accel, _ in spin(samples=37, degrees_total=360)]
        steps = [math.remainder(b - a, 360) for a, b in zip(headings, headings[1:])]
        for step in steps:
            self.assertAlmostEqual(step, 10.0, delta=1.5)

    def test_mirror_follows_the_gyro_turn_direction(self):
        for clockwise in (True, False):
            calibration = compass.fit(spin(clockwise=clockwise), 0.0)
            start, end = (calibration.sensor_heading(mag, accel) for _, mag, accel, _ in
                          (spin(clockwise=clockwise)[0], spin(clockwise=clockwise)[50]))
            turned = math.remainder(end - start, 360)
            self.assertGreater(turned if clockwise else -turned, 0)

    def test_heading_needs_alignment_then_matches_gps_course(self):
        calibration = compass.fit(spin(), 0.0)
        _, mag, accel, _ = spin()[0]
        self.assertIsNone(calibration.heading(mag, accel))
        for _ in range(compass.ALIGN_REQUIRED):
            calibration.align(mag, accel, 75.0)
        self.assertTrue(calibration.aligned)
        self.assertAlmostEqual(calibration.heading(mag, accel), 75.0, delta=0.5)

    def test_rejects_partial_turns_and_too_few_samples(self):
        with self.assertRaisesRegex(ValueError, "covered"):
            compass.fit(spin(degrees_total=180), 0.0)
        with self.assertRaisesRegex(ValueError, "samples"):
            compass.fit(spin(samples=50), 0.0)

    def test_save_and_load_round_trip(self):
        calibration = compass.fit(spin(), 5.0)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "compass-calibration.json"
            compass.save(path, calibration)
            self.assertEqual(compass.load(path), calibration)
            self.assertIsNone(compass.load(Path(directory) / "missing.json"))


if __name__ == "__main__":
    unittest.main()
