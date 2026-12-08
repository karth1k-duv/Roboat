"""Pilot's ROS 2 command gate: /roboat/cmd_vel drives only under the existing lease and safety rules."""

from http.client import HTTPConnection
import json
from pathlib import Path
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import roboat.ros.pilot_bridge as ros_bridge
from roboat.ros.pilot_bridge import VelocityRequest, drive_axes, pilot_state_fields, request_from_message, request_problem
import server


def message(surge=0.5, yaw=0.0, *, seconds=1000.0, sequence=1, valid=True, run_id="auto-1"):
    sec, frac = divmod(seconds, 1)
    stamp = SimpleNamespace(sec=int(sec), nanosec=int(round(frac * 1e9)))
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp), run_id=run_id, source="autonomy", sequence=sequence,
                           valid=valid, revision="test", surge_mps=surge, yaw_rate_rps=yaw)


class ConversionTests(unittest.TestCase):
    def test_message_conversion_validation_and_axes(self):
        request = request_from_message(message(0.9, 0.4, seconds=1000.25, sequence=7))
        self.assertEqual(request, VelocityRequest("auto-1", "autonomy", 7, 1000.25, True, "test", 0.9, 0.4))
        forward, turn = drive_axes(request)
        self.assertAlmostEqual(forward, 0.5)  # The repository thrust table: 0.5 thrust holds 0.9 m/s.
        self.assertAlmostEqual(turn, -0.25)  # Positive ROS yaw is a port turn; Pilot turn is starboard-positive.
        self.assertEqual(drive_axes(request_from_message(message(9, -9))), (1.0, 1.0))

    def test_axes_invert_the_mission_allocation_model(self):
        # The autonomy node publishes allocation.velocity(forward, turn). Pilot must recover the same
        # forward and turn the in-Pilot mission applies, or ROS-driven runs steer with a different gain.
        from roboat.autonomy.allocation import AllocationModel, default_model

        tuned = AllocationModel(default_model().thrust, yaw_rate_per_turn_radps=0.9)
        for model in (None, tuned):
            for forward, turn in ((0.3, 0.0), (0.5, 0.1), (0.22, -0.2), (0.6, 0.3), (-0.4, 0.05)):
                velocity = (model or default_model()).velocity(forward, turn)
                request = request_from_message(message(velocity.surge_mps, velocity.yaw_rate_radps))
                with self.subTest(model=model, forward=forward, turn=turn):
                    axes = drive_axes(request) if model is None else drive_axes(request, model)
                    self.assertAlmostEqual(axes[0], forward)
                    self.assertAlmostEqual(axes[1], turn)
        with self.assertRaises(ValueError):
            request_from_message(SimpleNamespace(**{**vars(message()), "header": SimpleNamespace(
                stamp=SimpleNamespace(sec=-1, nanosec=0))}))

    def test_request_problems(self):
        good = request_from_message(message())
        self.assertIsNone(request_problem(good, 1000.1))
        self.assertIn("invalid", request_problem(request_from_message(message(valid=False)), 1000.1))
        self.assertIn("stale", request_problem(good, 1000.35))
        self.assertIn("future", request_problem(good, 999.7))
        self.assertIn("finite", request_problem(request_from_message(message(float("nan"))), 1000.1))
        self.assertIn("older sequence", request_problem(good, 1000.1, good))
        # The first admitted command locks the run to its (run_id, source).
        self.assertIn("different run", request_problem(good, 1000.1,
                                                       request_from_message(message(run_id="other", sequence=0))))
        later = request_from_message(message(sequence=2))
        self.assertIsNone(request_problem(later, 1000.1, good))
        self.assertIn("different run", request_problem(later, 1000.1, SimpleNamespace(**{
            **vars(good), "source": "rogue"})))
        self.assertIsNone(ros_bridge.admission_problem(request_from_message(message(valid=False, sequence=2)),
                                                       1000.1, good))

    def test_command_stamps_use_wall_time_even_on_simulation_time(self):
        sec, nanosec = ros_bridge.wall_stamp(lambda: 1_700_000_000_250_000_000)
        self.assertEqual((sec, nanosec), (1_700_000_000, 250_000_000))
        stamp = SimpleNamespace(sec=sec, nanosec=nanosec)
        request = request_from_message(SimpleNamespace(**{**vars(message()), "header": SimpleNamespace(stamp=stamp)}))
        self.assertIsNone(request_problem(request, 1_700_000_000.3))
        node = (Path(server.__file__).parent / "ros2_ws/src/roboat_autonomy/roboat_autonomy/node.py").read_text(
            encoding="utf-8")
        self.assertIn("command.header.stamp.sec, command.header.stamp.nanosec = wall_stamp()", node)

    def test_pilot_state_fields(self):
        fields = pilot_state_fields({"mode": "simulation", "armed": 1, "lease_active": True, "heartbeat_ok": False,
                                     "stop_latched": False, "drive_source": "ros", "reason": None,
                                     "applied_pwm": (60, -20), "applied_capture_seconds": 12})
        self.assertEqual(fields["reason"], "")
        self.assertIs(fields["armed"], True)
        self.assertEqual(fields["applied_pwm"], [60, -20])
        self.assertEqual(fields["applied_capture_seconds"], 12.0)

    def test_without_ros_the_bridge_does_not_start(self):
        control = server.Control(100, True, pilot_password="p")
        with patch.dict("sys.modules", {"rclpy": None}):
            self.assertIsNone(ros_bridge.start(control, threading.Event(), "auto"))
            with self.assertRaises(RuntimeError):
                ros_bridge.start(control, threading.Event(), "on")
        self.assertIsNone(ros_bridge.start(control, threading.Event(), "off"))
        self.assertFalse(control.ros_bridge_ready)


class ControlRosTests(unittest.TestCase):
    def setUp(self):
        self.now = 1000.0
        self.enterContext(patch.object(server.time, "monotonic", lambda: self.now))
        self.enterContext(patch.object(server.time, "time", lambda: self.now))
        self.control = server.Control(100, True, pilot_password="p", simulation_only=True)
        self.control.ros_bridge_ready = True
        self.sequence = 0
        self.command_sequence = 0

    def arm(self):
        self.control.stop_pending = False
        self.control.serial_feedback(None, False, (0, 0))
        self.lease = self.control.arm()["lease"]
        self.control.serial_feedback(self.lease, True, (0, 0))
        self.drive()

    def drive(self, forward=0, turn=0, power=50):
        self.sequence += 1
        return self.control.drive({"seq": self.sequence, "lease": self.lease, "forward": forward, "turn": turn,
                                   "power": power})

    def command(self, surge=0.75, yaw=0.0, **options):
        self.command_sequence += 1
        options.setdefault("seconds", self.now)
        return self.control.ros_command(request_from_message(message(surge, yaw, sequence=self.command_sequence,
                                                                     **options)))

    def running(self):
        self.arm()
        token = self.control.ros_start({}, self.lease)["heartbeat_token"]
        self.control.ros_heartbeat(token)
        self.assertTrue(self.command())
        self.assertGreater(sum(self.control.target), 0)
        self.assertEqual(self.control.status()["drive_source"], ros_bridge.ROS_DRIVE_SOURCE)
        return token

    def assert_neutral(self):
        self.assertEqual(self.control.target, (0, 0))
        self.assertEqual(self.control.u92_target, (0, 0))

    def test_pilot_state_reports_the_applied_pwm_and_when_it_was_read(self):
        self.assertEqual(self.control.ros_pilot_state()["applied_capture_seconds"], 0.0)
        self.arm()
        self.control.serial_feedback(self.lease, True, (200, 100))
        self.control.u92_feedback(True, (90, -10))
        state = self.control.ros_pilot_state()
        self.assertEqual(state["applied_pwm"], (255, 90))
        self.assertEqual(state["applied_capture_seconds"], self.now)

    def test_pilot_state_gives_ros_localization_thrust_feedback(self):
        from roboat.autonomy.allocation import default_model
        from roboat.ros.localization import thrust_fraction

        command = {"valid": True, "surge_mps": 0.9, "yaw_rate_rps": 0.0}
        idle = pilot_state_fields(self.control.ros_pilot_state())
        self.assertEqual(thrust_fraction(idle, command, default_model()), 0.0)
        self.running()
        fields = pilot_state_fields(self.control.ros_pilot_state())
        self.assertGreater(thrust_fraction(fields, command, default_model()), 0.0)

    def test_ros_drive_matches_the_manual_mix_of_the_same_allocation(self):
        from roboat.autonomy.allocation import default_model

        velocity = default_model().velocity(0.5, 0.1)
        self.running()
        self.now += 0.05
        self.assertTrue(self.command(velocity.surge_mps, velocity.yaw_rate_radps))
        ros_targets = self.control.target, self.control.u92_target
        manual = server.Control(100, True, pilot_password="p", simulation_only=True)
        manual.stop_pending = False
        manual.serial_feedback(None, False, (0, 0))
        lease = manual.arm()["lease"]
        manual.serial_feedback(lease, True, (0, 0))
        manual.drive({"seq": 1, "lease": lease, "forward": 0.5, "turn": 0.1, "power": 50})
        self.assertEqual(ros_targets, (manual.target, manual.u92_target))

    def test_run_is_locked_to_its_first_publisher(self):
        self.running()
        target = self.control.target
        self.now += 0.05
        self.assertFalse(self.control.ros_command(request_from_message(
            message(-1.0, 0.8, seconds=self.now, sequence=99, run_id="intruder"))))
        intruder = request_from_message(message(-1.0, 0.8, seconds=self.now, sequence=99))
        self.assertFalse(self.control.ros_command(VelocityRequest(**{**vars(intruder), "source": "rogue"})))
        self.assertEqual(self.control.target, target)
        self.assertTrue(self.command(0.3))
        # A new run admits a new publisher.
        self.control.stop()
        self.arm()
        token = self.control.ros_start({}, self.lease)["heartbeat_token"]
        self.control.ros_heartbeat(token)
        self.assertTrue(self.control.ros_command(request_from_message(
            message(0.5, seconds=self.now, sequence=1, run_id="next"))))

    def test_fresh_invalid_command_neutralizes_immediately(self):
        self.running()
        self.now += 0.05
        self.assertFalse(self.command(valid=False))
        self.assert_neutral()
        self.assertTrue(self.control.ros_state()["active"])
        self.assertIn("invalid", self.control.ros_state()["reason"])
        stale = request_from_message(message(0.75, sequence=1, seconds=self.now))  # Replays an older sequence.
        self.assertFalse(self.control.ros_command(stale))
        self.assert_neutral()
        self.assertTrue(self.command())
        self.assertGreater(sum(self.control.target), 0)
        # An invalid command from a different publisher cannot touch the run.
        self.assertFalse(self.control.ros_command(request_from_message(
            message(seconds=self.now, sequence=500, valid=False, run_id="intruder"))))
        self.assertGreater(sum(self.control.target), 0)

    def test_commands_are_ignored_without_an_operator_started_run(self):
        self.assertFalse(self.command())
        self.arm()
        self.assertFalse(self.command())
        self.assert_neutral()
        self.assertEqual(self.control.status()["drive_source"], "manual")

    def test_start_requires_bridge_lease_neutral_and_real_time_confirmation(self):
        self.control.ros_bridge_ready = False
        self.arm()
        with self.assertRaisesRegex(server.Rejected, "bridge"):
            self.control.ros_start({}, self.lease)
        self.control.ros_bridge_ready = True
        with self.assertRaisesRegex(server.Rejected, "Arm drive"):
            self.control.ros_start({}, "other-lease")
        with self.assertRaisesRegex(server.Rejected, "confirmation only"):
            self.control.ros_start({"surge": 1}, self.lease)
        self.drive(forward=1)
        with self.assertRaisesRegex(server.Rejected, "neutral"):
            self.control.ros_start({}, self.lease)
        self.control = server.Control(100, False, pilot_password="p")
        self.control.ros_bridge_ready = True
        self.arm()
        with self.assertRaisesRegex(server.Rejected, "props-clear"):
            self.control.ros_start({}, self.lease)
        self.assertTrue(self.control.ros_start({"confirm_real_time": True}, self.lease)["active"])

    def test_first_heartbeat_is_required_before_drive(self):
        self.arm()
        token = self.control.ros_start({}, self.lease)["heartbeat_token"]
        self.assertFalse(self.command())
        self.assert_neutral()
        with self.assertRaisesRegex(server.Rejected, "different run"):
            self.control.ros_heartbeat("wrong")
        self.control.ros_heartbeat(token)
        self.assertTrue(self.command())

    def test_stop_ends_the_run_and_late_commands(self):
        self.running()
        self.control.stop()
        self.assert_neutral()
        self.assertIsNone(self.control.lease)
        self.assertFalse(self.command())
        self.assert_neutral()
        self.assertTrue(self.control.ros_pilot_state()["stop_latched"])

    def test_manual_override_disarms(self):
        self.running()
        self.drive(turn=0.5)
        self.assert_neutral()
        self.assertIsNone(self.control.lease)
        self.assertIn("Manual input", self.control.ros_state()["reason"])

    def test_350_ms_link_lapse_holds_neutral_and_60_s_idle_disarms(self):
        self.running()
        self.now = self.control.last_drive + server.BROWSER_TIMEOUT
        self.control.last_ack = self.now
        self.control.status()
        self.assert_neutral()
        self.assertTrue(self.control.link_paused)
        self.assertFalse(self.control.ros_state()["active"])
        self.assertFalse(self.command())
        self.now = self.control.last_drive + server.ARMED_IDLE_TIMEOUT
        self.control.last_ack = self.now
        self.control.status()
        self.assertIsNone(self.control.lease)

    def test_heartbeat_timeout_and_motor_link_loss_end_the_run(self):
        for failure in ("heartbeat", "motor_link", "controller"):
            with self.subTest(failure=failure):
                self.control = server.Control(100, True, pilot_password="p", simulation_only=True)
                self.control.ros_bridge_ready = True
                self.running()
                if failure == "heartbeat":
                    for _ in range(11):
                        self.now += 0.1
                        self.control.serial_feedback(self.lease, True, self.control.target)
                        self.drive()
                        self.command()
                    reason = "heartbeat timed out"
                elif failure == "motor_link":
                    self.control.serial_lost()
                    reason = "Motor link disconnected"
                else:
                    self.control.serial_feedback(self.lease, False, (0, 0))
                    reason = "controller disarmed"
                self.assert_neutral()
                self.assertFalse(self.control.ros_state()["active"])
                self.assertIn(reason, self.control.ros_state()["reason"])

    def test_stale_command_stream_holds_neutral_but_keeps_the_run(self):
        token = self.running()
        for _ in range(2):
            self.now += 0.16
            self.control.serial_feedback(self.lease, True, self.control.target)
            self.control.ros_heartbeat(token)
            self.drive()
        self.control.status()
        self.assert_neutral()
        self.assertEqual(self.control.ros_state()["status"], "holding")
        self.assertTrue(self.control.ros_state()["active"])
        self.assertFalse(self.command(seconds=self.now - 0.5))
        self.assertTrue(self.command())

    def test_thrust_slider_limits_and_zero_power_holds(self):
        self.running()
        full = sum(self.control.target)
        self.drive(power=20)
        self.command()
        self.assertLess(sum(self.control.target), full)
        self.drive(power=0)
        self.assert_neutral()
        self.command()
        self.assert_neutral()

    def test_ros_run_blocks_other_autonomy_and_vice_versa(self):
        self.running()
        with self.assertRaisesRegex(server.Rejected, "autonomous"):
            self.control.mission_start({}, self.lease)
        with self.assertRaisesRegex(server.Rejected, "autonomous"):
            self.control.goto_start({"lat": 40, "lon": -86}, self.lease)

    def test_pilot_state_reports_lease_heartbeat_and_source(self):
        state = self.control.ros_pilot_state()
        self.assertEqual((state["armed"], state["lease_active"], state["drive_source"]), (False, False, "manual"))
        self.running()
        state = self.control.ros_pilot_state()
        self.assertEqual((state["armed"], state["lease_active"], state["heartbeat_ok"], state["drive_source"]),
                         (True, True, True, "ros"))
        self.assertEqual(state["mode"], "simulation")


class RosHttpTests(unittest.TestCase):
    def setUp(self):
        self.control = server.Control(100, True, pilot_password="p", simulation_only=True)
        self.listener = self.enterContext(server.PilotServer(("127.0.0.1", 0), self.control, {}))
        worker = threading.Thread(target=self.listener.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True)
        worker.start()
        self.addCleanup(worker.join)
        self.addCleanup(self.listener.shutdown)
        self.origin = f"http://127.0.0.1:{self.listener.server_port}"

    def request(self, method, path, body=None, **headers):
        headers = {"Content-Type": "application/json", "X-Pilot-Password": "p", "Origin": self.origin, **headers}
        connection = HTTPConnection("127.0.0.1", self.listener.server_port, timeout=2)
        try:
            connection.request(method, path, json.dumps(body) if body is not None else None, headers)
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    def test_routes_use_password_origin_lease_and_token(self):
        for action in ("start", "heartbeat"):
            self.assertEqual(self.request("POST", "/api/gcs/ros/" + action, {}, **{"X-Pilot-Password": ""})[0], 401)
            self.assertEqual(self.request("POST", "/api/gcs/ros/" + action, {}, Origin="https://other.test")[0], 403)
        self.assertEqual(self.request("GET", "/api/gcs/ros/state", Host="other.test")[0], 403)
        self.assertEqual(self.request("GET", "/api/gcs/ros/state")[1]["status"], "idle")
        self.assertEqual(self.request("POST", "/api/gcs/ros/start", {})[0], 409)
        self.control.ros_bridge_ready = True
        with patch.multiple(server, BROWSER_TIMEOUT=5, SERIAL_STALE=5):
            self.control.serial_feedback(None, False, (0, 0))
            lease = self.control.arm()["lease"]
            self.control.serial_feedback(lease, True, (0, 0))
            self.control.drive({"seq": 1, "lease": lease, "forward": 0, "turn": 0, "power": 50})
            status, run = self.request("POST", "/api/gcs/ros/start", {}, **{"X-Pilot-Lease": lease})
            self.assertEqual(status, 200, run)
            self.assertEqual(self.request("POST", "/api/gcs/ros/heartbeat",
                                          {"heartbeat_token": run["heartbeat_token"]})[0], 200)
            status, stopped = self.request("POST", "/api/gcs/ros/stop")
            self.assertEqual(status, 200)
            self.assertFalse(stopped["active"])
            self.assertFalse(stopped["armed"])

    def test_removed_gate_and_virtual_automation_routes(self):
        self.assertEqual(self.request("POST", "/api/gate", {})[0], 404)
        for method, body in (("GET", None), ("POST", {})):
            route = "/api/gcs/automation/" + ("state" if method == "GET" else "plan")
            self.assertIn(self.request(method, route, body)[0], (404, 503))


def _ros_available():
    try:
        import rclpy  # noqa: F401
        import roboat_msgs.msg  # noqa: F401
    except ImportError:
        return False
    return True


@unittest.skipUnless(_ros_available(), "needs ROS 2 Jazzy and the roboat_msgs overlay")
class RosShutdownTests(unittest.TestCase):
    def test_sigterm_with_the_ros_bridge_exits_cleanly(self):
        # systemd stops roboat-live with SIGTERM. Pilot used to exit while the bridge thread was still in
        # rclpy, and the process aborted ("terminate called without an active exception", status 134).
        import os
        import signal
        import socket
        import subprocess
        import sys
        import tempfile
        import time

        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as temp, socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
            probe.close()
            password = Path(temp) / "password"
            password.write_text("test-password\n", encoding="utf-8")
            env = {**os.environ, "ROS_DOMAIN_ID": str(100 + port % 100), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
            process = subprocess.Popen(
                [sys.executable, "-B", str(root / "server.py"), "--simulate", "--simulation-only", "--gazebo", "off",
                 "--ros-bridge", "on", "--pilot-password-file", str(password), "--bind", "127.0.0.1",
                 "--port", str(port), "--gazebo-output-dir", temp],
                cwd=temp, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            try:
                deadline = time.monotonic() + 20
                while time.monotonic() < deadline:
                    with socket.socket() as client:
                        if client.connect_ex(("127.0.0.1", port)) == 0:
                            break
                    time.sleep(0.2)
                time.sleep(1.0)  # Let the bridge thread enter its spin loop.
                process.send_signal(signal.SIGTERM)
                output, _ = process.communicate(timeout=15)
            finally:
                if process.poll() is None:
                    process.kill()
                    process.communicate()
        self.assertEqual(process.returncode, 0, output[-2000:])
        self.assertNotIn("terminate called", output)


if __name__ == "__main__":
    unittest.main()
