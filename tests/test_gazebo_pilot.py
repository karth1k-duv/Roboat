"""Pilot's Simulation vessel is Gazebo only: allocation, zero output without a simulator, and link safety."""

import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
import unittest
from unittest.mock import patch

import server
from server import ARM, DRIVE, STOP, Control, GazeboLink, PilotServer, Rejected, mix
from roboat.autonomy.goto import distance_bearing
from roboat.simulation.gazebo_bridge import DrivePwm, LinkStatus
from roboat.simulation.gazebo_vessel import GazeboVessel, NOT_CONNECTED, parse_setting
from fake_gazebo import FakeGazebo


def armed(control, link=None):
    control.serial_feedback(None, False, (0, 0))
    lease = control.arm()["lease"]
    if link is not None:
        enabled, applied = link.exchange(ARM)
        control.serial_feedback(lease, enabled, applied)
    else:
        control.serial_feedback(lease, True, (0, 0))
    return lease


class AllocationTests(unittest.TestCase):
    def test_motor_balance_lowers_only_the_chosen_side(self):
        self.assertEqual(mix(1, 0, 100), (255, 255))
        self.assertEqual(mix(1, 0, 100, trim=10), (255, 229))
        self.assertEqual(mix(1, 0, 100, trim=-20), (204, 255))
        self.assertEqual(mix(-1, 0, 100, trim=10), (-255, -229))

    def test_drive_rejects_out_of_range_balance(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        lease = armed(control)
        for trim in (31, -31, 1.5, "5"):
            with self.subTest(trim=trim), self.assertRaises(Rejected):
                control.drive({"lease": lease, "seq": 1, "forward": 1, "turn": 0, "power": 100, "trim": trim})
        state = control.drive({"lease": lease, "seq": 1, "forward": 1, "turn": 0, "power": 50, "trim": 20})
        self.assertLess(state["requested_right_pwm"], state["requested_left_pwm"])

    def test_gate_route_and_virtual_automation_are_removed(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        with self.assertRaises(TypeError):
            control.arm(gate=True)
        self.assertNotIn("gate", control.status())
        self.assertFalse(hasattr(server, "SimulatedLink"))
        self.assertFalse(hasattr(server, "AutomationRunner"))


class GazeboLinkTests(unittest.TestCase):
    def setUp(self):
        self.vessel = FakeGazebo()
        self.link = GazeboLink(self.vessel)

    def test_holds_neutral_until_enabled_then_forwards_all_four_thrusters(self):
        self.assertEqual(self.link.exchange_u92((50, 50)), (0, 0))
        self.assertEqual(self.vessel.published[-1], DrivePwm())
        self.assertEqual(self.link.exchange(ARM), (True, (0, 0)))
        self.assertEqual(self.link.exchange(DRIVE, (40, -40)), (True, (40, -40)))
        self.assertEqual(self.link.exchange_u92((60, 70)), (60, 70))
        self.assertEqual(self.vessel.published[-1], DrivePwm(40, -40, 60, 70))
        self.assertEqual(self.link.exchange(STOP), (False, (0, 0)))
        self.assertEqual(self.vessel.published[-1], DrivePwm())
        self.assertEqual(self.link.exchange_u92((60, 70)), (0, 0))

    def test_drive_exchange_updates_all_four_thrusters_together(self):
        self.link.exchange(ARM)
        self.assertEqual(self.link.send_drive(DRIVE, (40, -40), (60, 70))(), (True, (40, -40)))
        self.assertEqual(self.vessel.published[-1], DrivePwm(40, -40, 60, 70))
        self.link.send_drive(DRIVE, (0, 0), (0, 0))()
        self.assertEqual(self.vessel.published[-1], DrivePwm())

    def test_link_worker_never_pairs_neutral_minn_kotas_with_stale_u92(self):
        now = [1000.0]
        vessel = FakeGazebo(clock=lambda: now[0])
        control = Control(100, simulated=True, pilot_password="test-Password", simulator=vessel)
        done = threading.Event()
        lease = None
        sequence = 0

        def next_frame(delay):
            nonlocal lease, sequence
            now[0] += max(delay, 0.05)
            if lease is None and control.last_ack is not None and not control.stop_pending:
                lease = control.arm()["lease"]
            if lease is not None:
                sequence += 1
                forward = 1 if sequence % 10 < 5 else 0
                control.drive({"lease": lease, "seq": sequence, "forward": forward, "turn": 0, "power": 60})
            if sequence >= 40:
                done.set()

        with (patch.object(server.time, "monotonic", lambda: now[0]), patch.object(server.time, "time", lambda: now[0]),
              patch.object(control.poll_link, "wait", next_frame)):
            server.run_link(control, done, None, None)
        self.assertTrue(any(drive.u92_left > 0 for drive in vessel.published))
        for drive in vessel.published:
            if (drive.minn_left, drive.minn_right) == (0, 0):
                self.assertEqual((drive.u92_left, drive.u92_right), (0, 0))

    def test_no_simulator_connected_acknowledges_controls_with_zero_output(self):
        self.vessel.disconnect()
        self.assertEqual(self.link.exchange(ARM), (True, (0, 0)))
        self.assertEqual(self.link.exchange(DRIVE, (200, 200)), (True, (0, 0)))
        self.assertEqual(self.link.exchange_u92((90, 90)), (0, 0))
        self.assertEqual(self.vessel.published, [])

    def test_network_loss_disarms_and_reconnect_requires_a_fresh_arm(self):
        self.link.exchange(ARM)
        self.assertEqual(self.link.exchange(DRIVE, (100, 100)), (True, (100, 100)))
        self.vessel.disconnect()
        self.assertEqual(self.link.exchange(DRIVE, (100, 100)), (False, (0, 0)))
        self.assertIn("Gazebo disconnected", self.link.disarm_reason)
        self.vessel.reconnect("fake-session")
        self.assertEqual(self.link.exchange(DRIVE, (100, 100)), (False, (0, 0)))
        self.assertEqual(self.vessel.published[-1], DrivePwm())
        self.assertEqual(self.link.exchange(ARM), (True, (0, 0)))
        self.assertEqual(self.link.exchange(DRIVE, (100, 100)), (True, (100, 100)))

    def test_new_gazebo_session_or_late_connection_disarms(self):
        self.link.exchange(ARM)
        self.vessel.reconnect("restarted-host")
        self.assertEqual(self.link.exchange(DRIVE, (100, 100)), (False, (0, 0)))
        self.assertIn("session changed", self.link.disarm_reason)
        self.assertEqual(self.vessel.published[-1], DrivePwm())
        self.vessel.disconnect()
        self.link.exchange(ARM)
        self.vessel.reconnect("late-host")
        self.assertEqual(self.link.exchange(DRIVE, (100, 100)), (False, (0, 0)))
        self.assertEqual(self.vessel.published[-1], DrivePwm())

    def test_host_that_needs_neutral_reports_zero_applied(self):
        self.link.exchange(ARM)
        self.vessel.needs_neutral = True
        self.assertEqual(self.link.exchange(DRIVE, (80, 80)), (True, (0, 0)))

    def test_close_publishes_neutral(self):
        self.link.exchange(ARM)
        self.link.exchange(DRIVE, (80, 80))
        self.link.close()
        self.assertEqual(self.vessel.published[-1], DrivePwm())


class ControlGazeboTests(unittest.TestCase):
    def test_disconnect_while_armed_disarms_pilot_with_a_clear_reason(self):
        vessel = FakeGazebo()
        control = Control(100, simulated=True, pilot_password="test-Password", simulator=vessel)
        link = GazeboLink(vessel)
        lease = armed(control, link)
        control.drive({"lease": lease, "seq": 1, "forward": 1, "turn": 0, "power": 50})
        vessel.disconnect()
        enabled, applied = link.exchange(DRIVE, control.target)
        control.serial_feedback(lease, enabled, applied, reason=link.disarm_reason)
        status = control.status()
        self.assertFalse(status["armed"])
        self.assertEqual((status["left"], status["right"]), (0, 0))
        self.assertEqual(control.target, (0, 0))

    def test_status_names_the_simulator_only_in_simulation(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        self.assertEqual(control.status()["simulator"]["detail"], f"{NOT_CONNECTED} (Gazebo is off)")
        self.assertFalse(control.status()["simulator"]["connected"])
        control = Control(100, simulated=True, pilot_password="test-Password", simulator=FakeGazebo())
        self.assertEqual(control.status()["simulator"]["detail"], "Gazebo connected")
        self.assertIsNone(Control(100, simulated=False, pilot_password="test-Password",
                                  simulator=FakeGazebo()).status()["simulator"])

    def test_realtime_never_constructs_or_publishes_to_gazebo(self):
        vessel = FakeGazebo()
        control = Control(100, simulated=False, pilot_password="test-Password", simulator=vessel)
        done = threading.Event()
        with (patch.object(server, "GazeboLink", side_effect=AssertionError("Gazebo link in Real time")),
              patch.object(server, "ArduinoLink", side_effect=lambda *a, **k: done.set() or (_ for _ in ()).throw(
                  OSError("no Uno in this test")))):
            server.run_link(control, done, object(), "COM-TEST")
        self.assertEqual(vessel.publish_calls, 0)
        self.assertEqual(control.status()["simulator"], None)

    def test_manual_drive_moves_the_gazebo_vessel_through_the_link_worker(self):
        now = [1000.0]
        vessel = FakeGazebo(clock=lambda: now[0])
        control = Control(100, simulated=True, pilot_password="test-Password", simulator=vessel)
        done = threading.Event()
        lease = None
        sequence = 0

        def next_frame(delay):
            nonlocal lease, sequence
            now[0] += max(delay, 0.05)
            if lease is None and control.last_ack is not None and not control.stop_pending:
                lease = control.arm()["lease"]
            if lease is not None:
                sequence += 1
                control.drive({"lease": lease, "seq": sequence, "forward": 1, "turn": 0, "power": 60})
            if sequence >= 60:
                done.set()

        with (patch.object(server.time, "monotonic", lambda: now[0]), patch.object(server.time, "time", lambda: now[0]),
              patch.object(control.poll_link, "wait", next_frame)):
            server.run_link(control, done, None, None)
        self.assertGreater(vessel.north, 1.0)
        self.assertTrue(any(drive.minn_left > 0 and drive.u92_left > 0 for drive in vessel.published))
        self.assertEqual(vessel.published[-1], DrivePwm())

    def test_go_to_point_uses_gazebo_gps_and_heading(self):
        now = [1000.0]
        vessel = FakeGazebo(clock=lambda: now[0])
        control = Control(100, simulated=True, pilot_password="test-Password", simulator=vessel)
        with patch.object(server.time, "monotonic", lambda: now[0]), patch.object(server.time, "time", lambda: now[0]):
            fix, heading = vessel.navigation()
            control.goto_tick(simulated=True, fix=fix, heading=heading)
            state = control.goto_state()
            self.assertEqual(state["heading_source"], "simulation")
            self.assertIsNone(state["gps_problem"])
            self.assertEqual(state["gps_accuracy_source"], "simulated")
            record, track = control.sim_gps()
            self.assertEqual(record["source"], "gazebo/gps")
            self.assertEqual(record["data"]["provenance"], "simulated")
            self.assertEqual(len(track), 1)
            vessel.disconnect()
            control.goto_tick(simulated=True, fix=None, heading=None)
            self.assertEqual(control.goto_state()["gps_problem"], "No valid GPS fix.")


class GazeboVesselTests(unittest.TestCase):
    def setUp(self):
        self.directory = Path(self.enterContext(TemporaryDirectory()))
        self.now = 2000.0

    def write_status(self, online=True, capture=None):
        (self.directory / "status.json").write_text(json.dumps({
            "online": online, "session": "abc", "host_stamp_ns": 5, "capture_seconds": capture or self.now,
            "timeout_s": 0.35, "needs_neutral": False, "detail": "Gazebo connected"}), encoding="utf-8")

    def write_record(self, name, kind, data, capture=None):
        record = {"schema_version": 1, "run_id": "r", "source": f"gazebo/{kind}", "sequence": 1,
                  "capture_seconds": capture or self.now, "revision": "t", "kind": kind, "valid": True,
                  "data": {"provenance": "simulated", "sim_stamp_ns": 1, **data}}
        (self.directory / name).write_text(json.dumps(record) + "\n", encoding="utf-8")

    def test_setting_parser(self):
        self.assertEqual(parse_setting("auto"), "local")
        self.assertEqual(parse_setting(None), "local")
        self.assertEqual(parse_setting("OFF"), "off")
        self.assertEqual(parse_setting("192.0.2.7"), "192.0.2.7")
        self.assertEqual(parse_setting("gazebo-laptop.local"), "gazebo-laptop.local")
        with self.assertRaises(ValueError):
            parse_setting("tcp://bad:80")

    def test_link_navigation_and_network_loss(self):
        vessel = GazeboVessel("auto", self.directory, clock=lambda: self.now)
        self.assertFalse(vessel.link().online)
        self.assertEqual(vessel.status()["detail"], NOT_CONNECTED)
        self.assertEqual(vessel.navigation(), (None, None))
        self.write_status()
        self.write_record("gps.jsonl", "gps", {"fix": True, "latitude_deg": 40.1, "longitude_deg": -86.2,
                                               "horizontal_accuracy_m": None})
        self.write_record("pose.jsonl", "pose", {"heading_deg": 370.0, "ground_speed_mps": 0.4,
                                                 "course_over_ground_deg": 12.0})
        fix, heading = vessel.navigation()
        self.assertEqual((fix.position.lat, fix.position.lon, fix.accuracy_m, fix.speed_mps), (40.1, -86.2, 0.1, 0.4))
        self.assertEqual(heading, 10.0)
        self.assertTrue(vessel.status()["connected"])
        self.now += 0.4  # The bridge stopped writing: the link expires without any network callback.
        self.assertFalse(vessel.link().online)
        self.assertEqual(vessel.navigation(), (None, None))
        self.assertEqual(vessel.status()["detail"], NOT_CONNECTED)

    def test_off_never_reads_or_publishes(self):
        self.write_status()
        vessel = GazeboVessel("off", self.directory, clock=lambda: self.now)
        self.assertFalse(vessel.link().online)
        self.assertFalse(vessel.publish(DrivePwm(10, 10, 0, 0), LinkStatus(True, "abc", 5, self.now, 1, False, "")))
        self.assertEqual(vessel.navigation(), (None, None))

    def test_publish_without_ros_is_zero_output_and_reported(self):
        self.write_status()
        vessel = GazeboVessel("auto", self.directory, clock=lambda: self.now)
        link = vessel.link()
        with patch.dict("sys.modules", {"rclpy": None}):
            self.assertFalse(vessel.publish(DrivePwm(10, 10, 0, 0), link))
        status = vessel.status()
        self.assertTrue(status["connected"])
        self.assertFalse(status["commands"])
        self.assertIn("commands unavailable", status["detail"])


class GazeboSensorFormatTests(unittest.TestCase):
    def test_gazebo_imu_files_read_like_the_real_zed_sidecars(self):
        from types import SimpleNamespace
        from roboat.autonomy.navigation import read_zed_yaw_batch
        from roboat.simulation.gazebo_bridge import RateMeter, Sample, YawWindow, imu_snapshot
        from roboat.telemetry.gcs_sources import zed_imu_status

        vector = SimpleNamespace
        imu = SimpleNamespace(linear_acceleration=vector(x=0.0, y=0.0, z=9.81),
                              angular_velocity=vector(x=0.0, y=0.0, z=0.5),
                              linear_acceleration_covariance=[0.0] * 9, angular_velocity_covariance=[0.0] * 9)
        meter = RateMeter()
        meter.tick(10.0)
        rate = meter.tick(10.01)
        self.assertAlmostEqual(rate, 100.0)
        window = YawWindow("zed1", "stream", "test")
        directory = Path(self.enterContext(TemporaryDirectory()))
        for sequence, now in enumerate((100.0, 100.01, 100.02), 1):
            snapshot = imu_snapshot(imu, Sample("run", "test", sequence, now, sequence * 10_000_000), "zed_front", rate)
            (directory / "zed1-yaw.json").write_text(json.dumps(window.add(snapshot)), encoding="utf-8")
            (directory / "zed1-imu.json").write_text(json.dumps(snapshot), encoding="utf-8")
        records, magnetometer = read_zed_yaw_batch(directory, 100.05)
        self.assertEqual([r.sequence for r in records], [1, 2, 3])
        self.assertIsNone(magnetometer)
        # Counterclockwise about up in the sidecar becomes Pilot's clockwise-positive yaw rate.
        self.assertAlmostEqual(records[0].data["yaw_rate_dps"], -math.degrees(0.5))
        front = zed_imu_status(directory, clock=lambda: 100.05)[0]
        self.assertTrue(front["valid"], front)
        self.assertEqual(front["measured_rate_hz"], 100.0)


class GazeboServerTests(unittest.TestCase):
    def test_previews_map_and_imu_follow_the_mode(self):
        directory = Path(self.enterContext(TemporaryDirectory()))
        vessel = GazeboVessel("auto", directory)
        control = Control(100, simulated=True, pilot_password="test-Password", simulator=vessel)
        previews = server.gazebo_previews(vessel, lambda: control.simulated)
        self.assertIn("/api/camera/gazebo-view.jpg", previews)
        self.assertEqual(previews["/api/camera/gazebo-view.jpg"].status()["name"], "Gazebo view")
        listener = self.enterContext(PilotServer(("127.0.0.1", 0), control, previews,
                                                 map_path=Path("real-map.jsonl"), zed_imu_dir=Path("real-imu")))
        self.assertEqual(set(listener.visible_previews()), set(previews))
        self.assertEqual(listener.current_map_path(), vessel.map_path)
        self.assertEqual(listener.current_imu_dir(), vessel.imu_dir)
        self.assertEqual({camera["name"] for camera in listener.camera_status()},
                         {"Gazebo ZED front", "Gazebo ZED rear", "Gazebo OAK", "Gazebo view"})
        control.simulated = False
        self.assertEqual(listener.visible_previews(), {})
        self.assertEqual(listener.current_map_path(), Path("real-map.jsonl"))
        self.assertEqual(listener.current_imu_dir(), Path("real-imu"))
        self.assertIsNone(previews["/api/camera/gazebo-view.jpg"].jpeg())
        self.assertEqual(server.gazebo_previews(GazeboVessel("off"), lambda: True), {})


if __name__ == "__main__":
    unittest.main()
