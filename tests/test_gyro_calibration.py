import json
import math
from pathlib import Path
from random import Random
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

from roboat.autonomy.pilot_mission import feed_calibrator
from roboat.core.records import Record
from roboat.localization.ekf import EkfConfig
from roboat.localization.gyro_calibration import SETTLE_S, GyroCalibration, GyroCalibrator
from roboat.localization.local_state import LocalState
from roboat.missions.mission_config import load_course
from roboat.missions.runner import Mission
from roboat.ros.autonomy import AutonomyCore
from roboat.ros.localization import LocalizationCore


CONFIG = EkfConfig.load()
RATE_HZ = 400


def sample(sequence, capture, rate_cw_dps, source="zed1", run_id="boot"):
    return Record(run_id, source, sequence, capture, "test", "zed_yaw", True,
                  {"yaw_rate_dps": rate_cw_dps, "device_seconds": capture})


def quiet(calibrator, seconds, bias_cw_dps, *, start=1.0, wave_dps=0.0, period_s=4.0, turn_dps=0.0, seed=3,
          first=1, source="zed1"):
    rng = Random(seed)
    sequence = first
    for index in range(int(seconds * RATE_HZ)):
        now = start + index / RATE_HZ
        rate = bias_cw_dps + turn_dps + wave_dps * math.sin(2 * math.pi * now / period_s) + rng.gauss(0, 0.16)
        calibrator.add(sample(sequence, now, rate, source))
        sequence += 1
    return start + seconds, sequence


class GyroCalibratorTests(unittest.TestCase):
    def test_quiet_window_measures_the_bias_through_wave_yaw(self):
        calibrator = GyroCalibrator()
        started, _ = quiet(calibrator, 60, 0.08, wave_dps=0.6, period_s=4.7)
        result = calibrator.result(started, CONFIG)
        self.assertTrue(result.accepted, result.reason)
        # Clockwise 0.08 deg/s is a counterclockwise EKF bias of -0.08 deg/s.
        self.assertAlmostEqual(math.degrees(result.mean_radps), -0.08, delta=0.005)
        self.assertLess(result.sigma_radps, CONFIG.initial_bias_sigma_radps)
        # Fused with the prior, the bias shrinks toward zero by the weight of the allowance.
        self.assertLess(abs(result.bias_radps), abs(result.mean_radps))
        self.assertGreater(abs(result.bias_radps), 0.85 * abs(result.mean_radps))
        self.assertEqual(result.evidence()["source"], "zed1")
        self.assertAlmostEqual(result.span_s, 60, delta=0.01)

    def test_only_the_newest_window_counts_and_short_waits_are_refused(self):
        calibrator = GyroCalibrator()
        started, _ = quiet(calibrator, 90, 0.05)
        self.assertAlmostEqual(calibrator.result(started, CONFIG).span_s, CONFIG.gyro_calibration_window_s,
                               delta=0.3)
        calibrator = GyroCalibrator()
        started, _ = quiet(calibrator, 3, 0.05)
        result = calibrator.result(started, CONFIG)
        self.assertFalse(result.accepted)
        self.assertIn("Only 3.0 s of quiet gyro", result.reason)
        self.assertIn("No quiet gyro", calibrator.result(started + 2, CONFIG).reason)

    def test_a_turning_hull_is_refused_rather_than_learned_as_bias(self):
        calibrator = GyroCalibrator()
        started, _ = quiet(calibrator, 30, 0.02, turn_dps=0.5)
        result = calibrator.result(started, CONFIG)
        self.assertFalse(result.accepted)
        self.assertIn("The hull turned before the start", result.reason)

    def test_drive_and_gaps_restart_the_window(self):
        calibrator = GyroCalibrator()
        _, sequence = quiet(calibrator, 10, 0.05)
        calibrator.moving(11.0)
        self.assertEqual(calibrator.quiet_s(11.0), 0)
        # Samples during the settle time after the drive goes neutral are not used.
        started, sequence = quiet(calibrator, 10, 0.05, start=11.0, first=sequence)
        self.assertAlmostEqual(calibrator.quiet_s(started), 10 - SETTLE_S, delta=0.3)
        # A missing sample starts over; an already-read sample is ignored.
        self.assertFalse(calibrator.add(sample(sequence - 1, started, 0.05)))
        self.assertAlmostEqual(calibrator.quiet_s(started), 10 - SETTLE_S, delta=0.3)
        quiet(calibrator, 2, 0.05, start=started + 0.01, first=sequence + 1)
        self.assertLess(calibrator.quiet_s(started + 2), 2.1)
        self.assertEqual(calibrator.after, ("boot", sequence + 2 * RATE_HZ))


class CalibratedEstimatorTests(unittest.TestCase):
    def setUp(self):
        self.course = load_course()

    def test_estimator_starts_from_the_calibrated_bias_of_the_same_gyro(self):
        calibration = GyroCalibration(True, None, 60.0, 24000, -0.0015, -0.0014, 0.0003, ("boot", "zed1", "test"),
                                      (1, 24000))
        for source, applied in (("zed1", True), ("zed2", False)):
            with self.subTest(source=source):
                state = LocalState(self.course.speed, 70.0, gyro_calibration=calibration)
                state.gyro(sample(1, 70.0, 0.0, source))
                bias, variance = state.ekf.state[4], state.ekf.snapshot()[5][4][4]
                self.assertIs(state.calibrated, applied)
                self.assertEqual(bias, -0.0014 if applied else 0.0)
                self.assertAlmostEqual(variance, (0.0003 if applied else CONFIG.initial_bias_sigma_radps) ** 2)

    def test_mission_records_the_calibration_it_started_with(self):
        calibrator = GyroCalibrator()
        started, sequence = quiet(calibrator, 20, 0.04)
        events = []
        mission = Mission(self.course, "run", "test", started, simulated=True, emit=events.append, tuning=None,
                          gyro_calibrator=calibrator)
        start = next(event for event in events if event.data.get("event") == "mission_start")
        self.assertTrue(start.data["gyro_calibration"]["accepted"])
        mission.ingest(sample(sequence, started, 0.04), started)
        self.assertTrue(mission.state.calibrated)
        snapshot = mission.status_snapshot()["gyro_calibration"]
        self.assertTrue(snapshot["applied"])
        self.assertAlmostEqual(snapshot["measured_ccw_dps"], -0.04, delta=0.01)
        bare = Mission(self.course, "run2", "test", started, simulated=True, emit=lambda _: None, tuning=None)
        self.assertFalse(bare.gyro_calibration.accepted)

    def test_pilot_reads_the_gyro_only_while_no_mission_runs(self):
        directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
        control = SimpleNamespace(lock=threading.Lock(), gyro_calibrator=GyroCalibrator(), _mission_active=False,
                                  drive_moving=False)

        def write(first, count):
            now = time.time()
            rows = [[n, now - (first + count - 1 - n) / RATE_HZ, n * 2_500_000, 0.03] for n in range(first, first + count)]
            (directory / "zed1-yaw.json").write_text(json.dumps(
                {"schema_version": 1, "source": "zed1", "stream_id": "boot", "revision": "abc", "samples": rows}),
                encoding="utf-8")
            return now

        now = write(1, 400)
        feed_calibrator(control, directory)
        self.assertAlmostEqual(control.gyro_calibrator.quiet_s(now), 1.0, delta=0.05)
        self.assertEqual(control.gyro_calibrator.after, ("boot", 400))
        # Thrust restarts the window; the samples read meanwhile still advance the reader.
        control.drive_moving = True
        now = write(401, 40)
        feed_calibrator(control, directory)
        self.assertEqual(control.gyro_calibrator.quiet_s(now), 0)
        self.assertEqual(control.gyro_calibrator.after, ("boot", 440))
        # A running mission reads the gyro itself.
        control.drive_moving, control._mission_active = False, True
        write(441, 400)
        feed_calibrator(control, directory)
        self.assertEqual(control.gyro_calibrator.after, ("boot", 440))


class RosCalibrationTests(unittest.TestCase):
    def test_localization_frame_and_autonomy_mission_start_calibrated(self):
        course = load_course()
        localization = LocalizationCore(course.speed, thrust_model=course.thrust)
        autonomy = AutonomyCore(lambda: course, "test", simulated=True, tuning=None, emit=lambda _: None)
        rng = Random(5)
        for index in range(30 * RATE_HZ):
            now = 1.0 + index / RATE_HZ
            rate = math.radians(0.05) + rng.gauss(0, 0.002)
            localization.on_imu(capture_seconds=now, yaw_rate_radps=rate, run_id="node", source="imu", revision="t")
            autonomy.on_imu(capture_seconds=now, yaw_rate_radps=rate, now=now)
        localization.reset(31.0, "mission@31")
        localization.on_imu(capture_seconds=31.0, yaw_rate_radps=0.0, run_id="node", source="imu", revision="t")
        self.assertTrue(localization.state.calibrated)
        self.assertAlmostEqual(math.degrees(localization.state.gyro_calibration.mean_radps), 0.05, delta=0.005)
        self.assertGreater(localization.state.ekf.state[4], 0)
        autonomy.start(31.0, "ros-mission")
        autonomy.on_imu(capture_seconds=31.0, yaw_rate_radps=0.0, now=31.0)
        self.assertTrue(autonomy.mission.state.calibrated)
        # Thrust starts the next window over.
        localization.on_thrust(0.4, 32.0)
        self.assertEqual(localization.calibrator.quiet_s(32.0), 0)


if __name__ == "__main__":
    unittest.main()
