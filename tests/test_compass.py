from dataclasses import asdict
import json
import math
from pathlib import Path
import tempfile
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from fake_gazebo import FakeGazebo
import server
from roboat.autonomy import compass
from roboat.autonomy.goto import Fix, Point
from roboat.autonomy.navigation import read_imu_sample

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
        calibration = compass.fit(spin(), 5.0, source="serial:12345")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "compass-calibration.json"
            compass.save(path, calibration)
            self.assertEqual(compass.load(path), calibration)
            self.assertIsNone(compass.load(Path(directory) / "missing.json"))

    def test_legacy_calibration_requires_recalibration(self):
        saved = asdict(compass.fit(spin(), 5.0, source="zed1"))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "compass-calibration.json"
            for missing in ("source", "reference_axis"):
                with self.subTest(missing=missing):
                    path.write_text(json.dumps({key: value for key, value in saved.items() if key != missing}))
                    control = server.Control(100, simulated=True, pilot_password="test-Password")
                    control.load_compass(path)
                    self.assertIsNone(compass.load(path))
                    self.assertIn("recalibrate", control.compass_state()["reason"].lower())

    def test_sidecar_binds_to_usb_serial_across_source_changes(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            base = {"capture_seconds": 10, "valid": True, "magnetometer_ut": [1, 2, 3]}
            (path / "zed1-imu.json").write_text(json.dumps({**base, "serial_number": "replacement"}))
            (path / "zed2-imu.json").write_text(json.dumps({**base, "serial_number": "original"}))
            self.assertEqual(read_imu_sample(path, 10.1, identity="serial:original")[0], "serial:original")
            self.assertIsNone(read_imu_sample(path, 10.1, identity="serial:missing"))
            self.assertIsNone(read_imu_sample(path, 10.1, identity="zed1"))
            (path / "zed1-imu.json").write_text(json.dumps(base))
            self.assertEqual(read_imu_sample(path, 10.1, identity="zed1")[0], "zed1")


class CompassControlTest(unittest.TestCase):
    def setUp(self):
        import server
        from tests.test_u92_drive import armed_control
        self.server = server
        self.armed_control = armed_control

    def test_missing_magnetometer_clears_the_heading(self):
        control = self.server.Control(100, simulated=False, pilot_password="test-Password")
        control.compass = compass.fit(spin(), 0.0, source="zed1")
        _, mag, accel, _ = spin()[0]
        for _ in range(compass.ALIGN_REQUIRED):
            control.compass.align(mag, accel, 90.0)
        self.enterContext(patch("server.time.time", return_value=1.1))
        control.compass_tick(("zed1", 1.0, mag, list(accel), 0.0), None)
        self.assertIsNotNone(control.compass_heading)
        self.assertEqual(control.compass_capture, 1.0)
        control.compass_tick(("zed1", 1.1, None, list(accel), 0.0), None)
        self.assertIsNone(control.compass_heading)

    def test_calibration_is_refused_while_armed(self):
        control, _lease = self.armed_control()
        with self.assertRaises(self.server.Rejected):
            control.compass_start()
        with self.assertRaises(self.server.Rejected):
            control.compass_clear()

    def test_arming_cancels_calibration(self):
        control = server.Control(100, simulated=True, pilot_password="test-Password")
        control.compass_start()
        control.serial_feedback(None, False, (0, 0))
        control.arm()
        self.assertIsNone(control.compass_session)
        self.assertIn("canceled", control.compass_state()["reason"])

    def test_calibration_waits_for_uno_to_acknowledge_disarm(self):
        control, _lease = self.armed_control()
        control.stop()
        for firmware_armed in (True, False):
            with self.subTest(firmware_armed=firmware_armed):
                control.serial_feedback(None, firmware_armed, (0, 0))
                with self.assertRaises(server.Rejected):
                    control.compass_start()

    def test_monitor_armed_feedback_and_servo_lease_block_calibration(self):
        control = server.Control(100, simulated=True, pilot_password="test-Password")
        link = server.GazeboLink(FakeGazebo())
        control.uno_feedback("monitor", link, True, (0, 0), (0, 0))
        with self.assertRaises(server.Rejected):
            control.compass_start()
        control.uno_feedback("monitor", link, False, (0, 0), (0, 0))
        control.exchange_actuator(link)
        control.compass_start()
        control.actuator_request("arm", {})
        self.assertFalse(control.compass_state()["calibrating"])
        with self.assertRaises(server.Rejected):
            control.compass_start()

    def test_calibration_expires_when_selected_zed_stops_publishing(self):
        control = server.Control(100, simulated=True, pilot_password="test-Password")
        clock = self.enterContext(patch("server.time.monotonic"))
        clock.return_value = 0
        control.compass_start()
        _, mag, accel, yaw = spin()[0]
        with patch("server.time.time", return_value=1000):
            control.compass_tick(("zed1", 1000, mag, accel, yaw), None)
            self.assertEqual(control.compass_state()["samples"], 1)
            clock.return_value = server.COMPASS_CALIBRATION_SECONDS
            control.compass_tick(None, None)
        state = control.compass_state()
        self.assertFalse(state["calibrating"])
        self.assertIn("Calibration failed", state["reason"])

    def test_compass_save_leaves_stop_lock_available(self):
        control = server.Control(100, simulated=False, pilot_password="test-Password")
        control.compass_path = Path("unused-calibration.json")
        control.compass = compass.fit(spin(), 0, source="zed1")

        def save(_path, snapshot):
            self.assertFalse(control.lock._is_owned())
            self.assertEqual(snapshot, control.compass)
            control.stop()

        with patch("server.compass.save", side_effect=save) as write:
            control._save_compass(control.compass)
        write.assert_called_once()
        self.assertTrue(control.stop_pending)

    def test_worker_snapshots_calibration_under_lock_and_tolerates_clear_during_read(self):
        control = server.Control(100, simulated=False, pilot_password="test-Password")
        done = Event()
        test = self

        class Calibration:
            @property
            def source(self):
                test.assertTrue(control.lock._is_owned())
                return "serial:original"

        control.compass = Calibration()

        def clear_during_read(_directory, now, *, identity):
            self.assertEqual(identity, "serial:original")
            control.compass_clear()
            done.set()
            return identity, now, [1, 2, 3], UP, 0.0

        with patch("server.read_imu_sample", side_effect=clear_during_read) as read:
            server.run_autopilot(control, done, SimpleNamespace(navigation=lambda: None), None)
        read.assert_called_once()
        self.assertIsNone(control.compass)
        self.assertIsNone(control.compass_heading)

class CompassSafetyTest(unittest.TestCase):
    def test_alignment_requires_continuous_forward_motion_and_matching_camera(self):
        control = server.Control(100, simulated=False, pilot_password="test-Password")
        control.compass = compass.fit(spin(), 0.0, source="serial:original")
        control.drive_limits = 200, server.MAX_BUDGET_AMPS, 0, 0, "all"
        _, mag, accel, _ = spin()[0]
        now = 10
        self.enterContext(patch("server.time.monotonic", side_effect=lambda: now))
        self.enterContext(patch("server.time.time", side_effect=lambda: now))

        def sample(speed=1.5, camera="serial:original", epoch=None):
            fix = Fix(Point(40.0, -86.0), now, 1.0, speed, 120.0, epoch=epoch)
            control.compass_tick((camera, now, mag, accel, 0.0), fix)

        for reset in (-0.6, 0, 0.1):
            with self.subTest(reset=reset):
                control._apply_drive(0.6, 0, 50)
                now += 1
                control._apply_drive(reset, 0, 50)
                sample()
                control._apply_drive(0.6, 0, 50)
                now += 1.9
                sample()
                self.assertEqual(control.compass.alignment_updates, 0)
                control.stop()
                self.assertIsNone(control.forward_since)
                self.assertEqual(control.last_forward, 0)

        control._apply_drive(0.6, 0, 50)
        now += 2.1
        sample(camera="serial:replacement", epoch=7)
        self.assertEqual(control.compass.alignment_updates, 0)
        sample(epoch=7)
        now += 0.1
        sample(epoch=7)
        self.assertEqual(control.compass.alignment_updates, 0)
        sample(speed=compass.ALIGN_MIN_SPEED_MPS, epoch=8)
        self.assertEqual(control.compass.alignment_updates, 0)
        sample(epoch=9)
        self.assertEqual(control.compass.alignment_updates, 1)
        now += 0.1
        sample(epoch=9)
        self.assertEqual(control.compass.alignment_updates, 1)

    def test_blind_acquisition_is_capped(self):
        from roboat.autonomy.goto import ACQUIRE_MAX_THRUST, Fix, Guidance, Point

        guidance = Guidance(Point(40.001, -86.0), speed_limit=1.0)
        command = guidance.step(10, Fix(Point(40.0, -86.0), 10, 1.0, 0.0), None)
        self.assertEqual((command.status, command.left), ("acquiring", ACQUIRE_MAX_THRUST))
