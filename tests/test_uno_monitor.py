from email.message import Message
import json
from tempfile import TemporaryDirectory
from threading import Event
import unittest
from unittest.mock import Mock, patch

from roboat.propulsion.acquisition import poll_motor
from roboat.propulsion.recording import TrialRecorder
from fake_gazebo import FakeGazebo
from server import Control, PilotHandler, SERIAL_PERIOD, UNO_RESET_SECONDS, run_link


class Clock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def time(self):
        return 1000 + self.now

    def advance(self, seconds):
        self.now += seconds


class FakePort:
    def __init__(self, serial):
        self.serial = serial
        self.frames = []
        self.reset_times = []

    def write(self, frame):
        self.frames.append(frame.decode("ascii").split())
        return len(frame)

    def read_until(self, separator, size):
        command, sequence, *payload = self.frames[-1]
        if command == "B1":
            if self.serial.failed_reply:
                return b""
            armed = int(self.serial.armed_reply)
            self.serial.armed_reply = False
            return f"OK1 {sequence} {armed} 0 0{self.serial.capabilities}\n".encode("ascii")
        if command == "U1":
            return f"OKU {sequence} 0 0\n".encode("ascii")
        if command == "S1" and payload == ["X"]:
            return f"OKS {sequence} B 0\n".encode("ascii")
        raise AssertionError(f"Unexpected fake serial frame: {self.frames[-1]}")

    def reset_input_buffer(self):
        self.reset_times.append(self.serial.clock.monotonic())

    def close(self):
        if self.serial.close_failures:
            self.serial.close_failures -= 1
            self.serial.events.append("close failed")
            raise OSError("fake close failure")
        self.serial.events.append("close")
        self.serial.owner = None


class FakeSerial:
    def __init__(self, clock):
        self.clock = clock
        self.attempts = []
        self.ports = []
        self.events = []
        self.owner = None
        self.missing = False
        self.failed_reply = False
        self.armed_reply = False
        self.close_failures = 0
        self.capabilities = " S1 U1"

    def Serial(self, port, baudrate, *, timeout, write_timeout):
        assert port == "FAKE-UNO" and baudrate == 115200
        assert self.owner is None, "Overlapping serial owners"
        self.attempts.append(self.clock.monotonic())
        if self.missing:
            raise OSError("fake port absent")
        self.owner = FakePort(self)
        self.ports.append(self.owner)
        self.events.append("open")
        return self.owner


class UnoMonitorTests(unittest.TestCase):
    def setUp(self):
        # A connected Gazebo fake moves while the physical Uno must still see only neutral frames.
        self.control = Control(100, simulated=True, pilot_password="test-key", simulator=FakeGazebo())
        self.done = Event()
        self.clock = Clock()
        self.serial = FakeSerial(self.clock)
        self.enterContext(patch("server.time", self.clock))

    def run_worker(self, tick, *, port="FAKE-UNO", fallback_drive_port=None):
        def poll_wait(seconds):
            self.clock.advance(seconds)
            tick()
            self.assertLess(self.clock.now, 12, "Serial loop did not reach the expected state")

        def wake_wait(seconds):
            if not self.control.wake_link.is_set():
                self.clock.advance(seconds)
            return self.control.wake_link.is_set()

        with patch.object(self.control.poll_link, "wait", side_effect=poll_wait), \
                patch.object(self.control.wake_link, "wait", side_effect=wake_wait):
            run_link(self.control, self.done, self.serial, port, fallback_drive_port=fallback_drive_port)

    def api_status(self):
        handler = PilotHandler.__new__(PilotHandler)
        handler.path = "/api/status"
        handler.server = Mock(control=self.control, camera_previews={}, https_port=None, tls=None, host_aliases=(),
                              visible_previews=lambda: {})
        handler.headers = Message()
        handler.headers["Host"] = "127.0.0.1:8080"
        handler.connection = Mock()
        handler.connection.getsockname.return_value = ("127.0.0.1", 8080)
        handler.reply = Mock()
        handler.do_GET()
        code, body = handler.reply.call_args.args
        self.assertEqual(code, 200)
        return json.loads(json.dumps(body))

    def assert_monitor_frames(self, port):
        for command, _, *payload in port.frames:
            self.assertIn((command, payload), (("B1", ["0", "0", "0"]), ("U1", ["0", "0"])))

    def test_moving_simulator_and_actuator_send_only_neutral_to_uno(self):
        lease = None
        servo_lease = None
        sequence = 0
        idle = driven = None

        def tick():
            nonlocal lease, servo_lease, sequence, idle, driven
            status = self.api_status()
            if status["uno"]["connected"] and lease is None:
                idle = status
                lease = self.control.arm()["lease"]
            if lease is not None:
                sequence += 1
                self.control.drive({"lease": lease, "seq": sequence, "forward": 1, "turn": 0, "power": 40})
                if sequence == 3:
                    servo_lease = self.control.actuator_request("position", {"position": "A"})["lease"]
                elif servo_lease is not None:
                    self.control.actuator_request("heartbeat", {"lease": servo_lease})
                if sequence == 25:
                    driven = status
                    self.done.set()

        self.run_worker(tick)
        self.assertTrue(idle["online"])
        self.assertTrue(idle["simulated"])
        self.assertFalse(idle["firmware_armed"])
        self.assertEqual((idle["left"], idle["right"]), (0, 0))
        self.assertTrue(driven["firmware_armed"])
        self.assertGreater(driven["left"], 0)
        self.assertGreater(driven["u92_left"], 0)
        self.assertEqual(driven["actuator"]["position"], "A")
        uno = driven["uno"]
        self.assertTrue(uno["connected"])
        self.assertFalse(uno["firmware_armed"])
        self.assertEqual(uno["mode"], "monitor")
        self.assertLessEqual(uno["age_seconds"], SERIAL_PERIOD + 1e-9)
        self.assertGreater(uno["last_reply_seconds"], 1000)
        self.assertEqual(uno["applied"], [0, 0])
        self.assertEqual(uno["u92_applied"], [0, 0])
        self.assertTrue(uno["supports_u92"])
        self.assertTrue(uno["supports_actuator"])
        self.assertIsNone(uno["reason"])
        port, = self.serial.ports
        self.assertGreaterEqual(len(port.frames), 50)
        self.assert_monitor_frames(port)
        self.assertEqual(port.frames[-1][2:], ["0", "0", "0"])

    def test_absent_port_retries_without_stopping_simulation(self):
        self.serial.missing = True
        snapshots = []

        def tick():
            status = self.api_status()
            self.assertTrue(status["online"])
            self.assertTrue(status["simulated"])
            if len(self.serial.attempts) == 1:
                snapshots.append(status["uno"])
            elif len(self.serial.attempts) == 2:
                self.serial.missing = False
            if status["uno"]["connected"]:
                self.done.set()

        with patch("builtins.print") as log:
            self.run_worker(tick)
        self.assertEqual(len(self.serial.attempts), 3)
        self.assertTrue(all(b - a >= 2 for a, b in zip(self.serial.attempts, self.serial.attempts[1:])))
        self.assertFalse(snapshots[0]["connected"])
        self.assertEqual(snapshots[0]["reason"], "Uno not connected: fake port absent")
        self.assert_monitor_frames(self.serial.ports[0])
        log.assert_not_called()

    def test_linux_drive_fallback_does_not_open_a_monitor(self):
        self.run_worker(self.done.set, port=None, fallback_drive_port="FAKE-UNO")
        self.assertFalse(self.serial.attempts)

    def test_disconnect_reopens_for_monitoring_and_retains_last_reply_age(self):
        offline = None

        def tick():
            nonlocal offline
            uno = self.api_status()["uno"]
            if uno["connected"]:
                if len(self.serial.ports) == 2:
                    self.done.set()
                else:
                    self.serial.failed_reply = True
            if uno["reason"] == "Uno not connected: No valid Arduino reply.":
                offline = uno
                self.serial.failed_reply = False

        self.run_worker(tick)
        self.assertEqual(self.serial.events, ["open", "close", "open", "close"])
        self.assertFalse(offline["connected"])
        self.assertGreater(offline["age_seconds"], 0)
        for port in self.serial.ports:
            self.assert_monitor_frames(port)

    def test_armed_reply_resends_stop_and_warns_even_after_disarm(self):
        self.serial.capabilities = " S1"
        self.serial.armed_reply = True
        snapshot = {}

        def tick():
            status = self.api_status()["uno"]
            if status["connected"]:
                snapshot.update(status)
                self.done.set()

        self.run_worker(tick)
        port, = self.serial.ports
        self.assertEqual(port.frames, [["B1", str(i), "0", "0", "0"] for i in range(1, 4)])
        self.assertFalse(snapshot["firmware_armed"])
        self.assertEqual(snapshot["warning"], "Uno reported armed after STOP in Simulation.")
        self.assertFalse(snapshot["supports_u92"])
        self.assertIsNone(snapshot["u92_applied"])

    def test_mode_switch_closes_monitor_before_opening_drive(self):
        drive_snapshot = {}

        def tick():
            status = self.api_status()
            if status["uno"]["connected"]:
                if status["simulated"]:
                    self.control.change_mode("realtime")
                else:
                    drive_snapshot.update(status)
                    self.done.set()

        self.run_worker(tick)
        self.assertEqual(self.serial.events, ["open", "close", "open", "close"])
        monitor, drive = self.serial.ports
        self.assert_monitor_frames(monitor)
        self.assertEqual(monitor.frames[-1][2:], ["0", "0", "0"])
        self.assertEqual(drive.frames[0][2:], ["0", "0", "0"])
        self.assertEqual(len(monitor.reset_times), 1)
        self.assertEqual(len(drive.reset_times), 1)
        for port, opened in zip(self.serial.ports, self.serial.attempts):
            self.assertGreaterEqual(port.reset_times[0] - opened + 1e-9, UNO_RESET_SECONDS)
        self.assertEqual(drive_snapshot["uno"]["mode"], "drive")
        self.assertTrue(drive_snapshot["online"])
        self.assertFalse(drive_snapshot["armed"])

    def test_drive_waits_for_monitor_close_to_succeed(self):
        def tick():
            status = self.api_status()
            if status["uno"]["connected"]:
                if status["simulated"]:
                    self.serial.close_failures = 1
                    self.control.change_mode("realtime")
                else:
                    self.done.set()

        self.run_worker(tick)
        self.assertEqual(self.serial.events, ["open", "close failed", "close", "open", "close"])

    def test_motor_and_safety_recorder_sources_use_monitor_feedback(self):
        snapshots = []

        def tick():
            status = self.api_status()
            if status["uno"]["connected"]:
                self.control.arm()
                snapshots.append(self.api_status())
                self.done.set()

        self.run_worker(tick)
        status, = snapshots
        self.assertTrue(status["armed"])
        at = self.clock.time()
        shutdown = Event()

        def wait(seconds):
            shutdown.set()

        with TemporaryDirectory() as directory:
            recorder = TrialRecorder(directory, "test-revision")
            def record_sources(pilot):
                shutdown.clear()
                with patch.object(shutdown, "wait", side_effect=wait):
                    poll_motor(recorder, shutdown, 8080, status_reader=lambda port: pilot,
                               clock=lambda: at, monotonic=self.clock.monotonic)
                with patch("roboat.propulsion.recording.time.time", return_value=at):
                    return recorder.snapshot()

            recorded = record_sources(status)
            reason = "Uno not connected: fake USB disconnect"
            offline = record_sources({**status, "uno": {**status["uno"], "connected": False, "reason": reason}})
        for kind in ("motor", "safety"):
            self.assertEqual(recorded["source_status"][kind]["state"], "live")
            self.assertEqual(offline["source_status"][kind], {"state": "invalid", "reason": reason})
            record = recorded["latest"][kind]
            self.assertEqual(record["source"], "uno-monitor")
            self.assertEqual(record["capture_seconds"], status["uno"]["last_reply_seconds"])
            data = record["data"]
            self.assertEqual(data["provenance"], "controller_feedback")
            self.assertEqual(data["provenance_detail"], "Pilot in Simulation, Uno in monitor mode")
            self.assertEqual(data["uno_mode"], "monitor")
            self.assertEqual(data["u92_applied"], [0, 0])
            self.assertEqual((data["applied_left_pwm"], data["applied_right_pwm"]), (0, 0))
        self.assertFalse(recorded["latest"]["safety"]["data"]["firmware_armed"])
        self.assertFalse(recorded["latest"]["safety"]["data"]["drive_armed"])
        self.assertIsNone(recorded["latest"]["safety"]["data"]["actuator_armed"])
