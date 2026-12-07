from io import BytesIO
import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from fake_gazebo import FakeGazebo
from server import ArduinoLink, BROWSER_TIMEOUT, Control, PilotHandler, Rejected, GazeboLink


class MemoryPilotHandler(PilotHandler):
    def __init__(self, control, request):
        self.server = SimpleNamespace(control=control, camera_previews={}, tls=None, host_aliases=())
        self.connection = SimpleNamespace(getsockname=lambda: ("127.0.0.1", 8080))
        self.rfile = BytesIO(request)
        self.wfile = BytesIO()
        self.client_address = ("127.0.0.1", 0)
        self.handle_one_request()


class ActuatorTest(unittest.TestCase):
    def setUp(self):
        self.now = 1.0
        clock = patch("server.time.monotonic", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.control = Control(100, simulated=True, pilot_password="test-Password")
        self.link = GazeboLink(FakeGazebo())
        self.tick()

    def tick(self):
        self.control.serial_feedback(None, False, (0, 0))
        self.control.exchange_actuator(self.link)

    def arm(self, lease=None):
        return self.control.actuator_request("arm", {"lease": lease})["lease"]

    def advance_serial(self, seconds):
        for _ in range(10):
            self.now += seconds / 10
            self.tick()

    def set_position(self, lease, position):
        return self.control.actuator_request("position", {"lease": lease, "position": position})

    def test_one_click_dispatches_one_move_with_no_prior_arm(self):
        with patch.object(self.link, "exchange_actuator", wraps=self.link.exchange_actuator) as serial:
            move = self.set_position(None, "A")
            self.assertTrue(move["pending"])
            self.assertFalse(move["armed"])
            for lease in (None, "foreign", move["lease"]):
                with self.subTest(lease=lease), self.assertRaises(Rejected):
                    self.set_position(lease, "B")
            for _ in range(3):
                self.tick()
            self.assertEqual([call.args[0] for call in serial.call_args_list], ["R", "A", "H"])
            self.assertEqual(self.control.status()["actuator"]["position"], "A")
            self.assertFalse(self.link.actuator_armed)
            self.set_position(move["lease"], "B")
            self.tick()
            self.tick()
            self.assertEqual([call.args[0] for call in serial.call_args_list[-2:]], ["R", "B"])
            self.assertEqual(self.link.position, "B")

    def test_one_click_browser_watchdog_returns_down_in_both_modes(self):
        for simulated in (True, False):
            with self.subTest(simulated=simulated):
                self.control = Control(100, simulated=simulated, pilot_password="test-Password")
                self.link = GazeboLink(FakeGazebo())
                self.tick()
                move = self.set_position(None, "A")
                self.tick()
                self.tick()
                self.assertEqual(self.link.position, "A")
                self.advance_serial(BROWSER_TIMEOUT / 2)
                self.control.actuator_request("heartbeat", {"lease": move["lease"]})
                self.advance_serial(BROWSER_TIMEOUT / 2 + 0.01)
                self.assertEqual(self.link.position, "A")
                self.advance_serial(BROWSER_TIMEOUT / 2)
                self.assertEqual(self.link.position, "B")
                with self.assertRaisesRegex(Rejected, "heartbeat timed out"):
                    self.set_position(move["lease"], "A")

    def test_one_click_with_old_servo_epoch_cannot_move_after_stop(self):
        epoch = self.control.status()["servo_epoch"]
        self.set_position(None, "A")
        self.tick()  # R has reached the controller, but A has not.
        self.control.stop()
        self.tick()
        self.control.stop_pending = False  # This fixture stands in for the link worker.
        with self.assertRaisesRegex(Rejected, "predates a stop"):
            self.control.actuator_request("position", {"position": "A", "servo_epoch": epoch})
        self.assertEqual(self.link.position, "B")
        self.assertFalse(self.link.actuator_armed)

    def test_http_position_body_received_after_stop_is_rejected(self):
        request = (b"POST /api/actuator/position HTTP/1.1\r\n"
                   b"Host: 127.0.0.1:8080\r\nOrigin: http://127.0.0.1:8080\r\n"
                   b"X-Pilot-Password: test-Password\r\n\r\n")

        def read_body(_handler):
            self.control.stop()
            self.tick()
            self.control.stop_pending = False
            return {"position": "A"}

        with patch.object(PilotHandler, "read_body", read_body):
            response = MemoryPilotHandler(self.control, request)
        self.assertIn(b" 409 ", response.wfile.getvalue().splitlines()[0])
        self.assertFalse(self.control.status()["actuator"]["pending"])

    def test_one_arm_grants_one_move_and_holds_disarmed(self):
        with self.assertRaises(Rejected):
            self.set_position("foreign", "A")
        lease = self.arm()
        with self.assertRaises(Rejected):
            self.arm()
        self.assertFalse(self.set_position(lease, "A")["armed"])
        self.tick()
        self.assertEqual(self.link.position, "B")
        self.assertTrue(self.link.actuator_armed)
        self.tick()
        self.assertEqual(self.link.position, "A")
        self.assertFalse(self.link.actuator_armed)
        with self.assertRaises(Rejected):
            self.set_position(lease, "B")
        self.control.actuator_request("heartbeat", {"lease": lease})
        self.tick()
        self.assertEqual(self.link.position, "A")
        next_lease = self.arm(lease)
        with self.assertRaises(Rejected):
            self.set_position(lease, "B")
        self.set_position(next_lease, "B")
        self.tick()
        self.tick()
        self.assertEqual(self.link.position, "B")

    def test_stop_cancels_in_flight_position(self):
        lease = self.arm()
        self.tick()
        self.set_position(lease, "A")
        self.control.stop()
        with self.assertRaises(Rejected):
            self.arm()
        self.tick()
        self.assertEqual(self.link.position, "B")
        self.assertFalse(self.link.actuator_armed)
        with self.assertRaises(Rejected):
            self.set_position(lease, "A")

    def test_live_actuator_keeps_the_original_deadline(self):
        self.control = Control(100, simulated=False, pilot_password="test-Password")
        self.tick()
        lease = self.arm()
        self.advance_serial(BROWSER_TIMEOUT + 0.01)
        with self.assertRaisesRegex(Rejected, "heartbeat timed out"):
            self.control.actuator_request("heartbeat", {"lease": lease})

    def test_live_arm_waits_with_heartbeat_and_consumes_one_move(self):
        self.control = Control(100, simulated=False, pilot_password="test-Password")
        self.tick()
        lease = self.arm()
        for _ in range(60):
            self.now += 0.2
            self.control.actuator_request("heartbeat", {"lease": lease})
            self.tick()
        self.assertTrue(self.control.status()["actuator"]["armed"])
        self.assertFalse(self.set_position(lease, "B")["armed"])
        self.tick()
        self.assertEqual(self.link.position, "B")
        self.assertFalse(self.link.actuator_armed)
        with self.assertRaisesRegex(Rejected, "Arm the servo"):
            self.set_position(lease, "A")
        with self.assertRaisesRegex(Rejected, "Choose servo position A or B"):
            self.set_position(lease, "C")

    def test_simulated_arm_waits_indefinitely_and_consumes_one_move(self):
        lease = self.arm()
        for _ in range(60):
            self.advance_serial(1)
        heartbeat = self.control.actuator_request("heartbeat", {"lease": lease})
        self.assertTrue(heartbeat["armed"])
        self.assertIsNone(heartbeat["heartbeat_timeout_ms"])
        self.assertFalse(self.set_position(lease, "B")["armed"])
        self.tick()
        self.assertEqual(self.link.position, "B")
        with self.assertRaisesRegex(Rejected, "Arm the servo"):
            self.set_position(lease, "A")

    def test_serial_loss_requires_fresh_arm_and_clears_pending_move(self):
        lease = self.arm()
        self.set_position(lease, "B")
        self.control.serial_lost()
        self.assertFalse(self.control.status()["actuator"]["online"])
        self.link = GazeboLink(FakeGazebo())
        self.tick()
        with self.assertRaises(Rejected):
            self.set_position(lease, "B")
        self.assertEqual(self.link.position, "B")

    def test_actuator_does_not_change_propulsion_target(self):
        drive_lease = self.control.arm()["lease"]
        self.control.drive({"lease": drive_lease, "seq": 1, "forward": 1, "turn": 0, "power": 25})
        original = self.control.serial_target()
        self.set_position(None, "B")
        self.control.exchange_actuator(self.link)
        self.control.exchange_actuator(self.link)
        self.assertEqual(self.control.serial_target(), original)

    def test_http_route_requires_pilot_authentication_and_valid_position(self):
        def post(path, body, *, header="X-Pilot-Password", password=None,
                 host="127.0.0.1:8080", origin="http://127.0.0.1:8080"):
            payload = json.dumps(body).encode()
            request = (f"POST /api/actuator/{path} HTTP/1.1\r\n"
                       f"Host: {host}\r\nOrigin: {origin}\r\n"
                       "Content-Type: application/json\r\n"
                       f"Content-Length: {len(payload)}\r\n")
            if header:
                supplied = self.control.pilot_password if password is None else password
                request += f"{header}: {supplied}\r\n"
            response = MemoryPilotHandler(self.control, request.encode() + b"\r\n" + payload)
            headers, body = response.wfile.getvalue().split(b"\r\n\r\n", 1)
            return int(headers.split()[1]), json.loads(body)

        self.assertEqual(post("arm", {}, header=None)[0], 401)
        self.assertEqual(post("arm", {}, header="X-Boat-Code")[0], 401)
        self.assertEqual(post("arm", {}, password=self.control.pilot_password.upper())[0], 401)
        status, arm = post("arm", {})
        self.assertEqual(status, 200)
        self.assertTrue(arm["armed"])
        self.assertEqual(post("position", {"lease": arm["lease"], "position": 1600})[0], 400)
        self.assertEqual(post("position", {"lease": arm["lease"], "position": "B"})[0], 200)
        self.tick()
        self.tick()
        self.assertEqual(self.link.position, "B")

        self.control.stop()
        self.tick()
        self.control.stop_pending = False
        position = {"position": "A"}
        self.assertEqual(post("position", position, header=None)[0], 401)
        self.assertEqual(post("position", position, origin="http://foreign.test")[0], 403)
        self.assertEqual(post("position", position, host="foreign.test")[0], 403)
        self.assertEqual(post("position", {"position": "C"})[0], 400)
        self.assertFalse(self.control.status()["actuator"]["pending"])
        status, move = post("position", position)
        self.assertEqual(status, 200)
        self.assertTrue(move["pending"])
        self.assertEqual(post("heartbeat", {"lease": move["lease"]})[0], 200)
        self.tick()
        self.tick()
        self.assertEqual(self.link.position, "A")


class SerialActuatorTest(unittest.TestCase):
    def test_stop_accepts_firmware_rest_position_only_when_disarmed(self):
        serial = Mock()
        port = serial.Serial.return_value
        port.write.side_effect = len
        port.read_until.side_effect = [b"OKS 1 A 0\n", b"OKS 2 B 0\n", b"OKS 3 B 1\n"]
        link = ArduinoLink(serial, "test")
        self.assertEqual(link.exchange_actuator("X"), "A")
        self.assertEqual(link.exchange_actuator("X"), "B")
        with self.assertRaisesRegex(OSError, "Unexpected actuator reply"):
            link.exchange_actuator("X")

    def test_position_requires_matching_ack_and_disarmed_state(self):
        serial = Mock()
        port = serial.Serial.return_value
        port.write.side_effect = len
        port.read_until.side_effect = [b"OK1 1 0 0 0 S1\r\n", b"OKS 2 B 0\n", b"OKS 3 A 1\n"]
        link = ArduinoLink(serial, "test")
        self.assertEqual(link.exchange(0), (False, (0, 0)))
        self.assertTrue(link.supports_actuator)
        self.assertEqual(link.exchange_actuator("B"), "B")
        port.write.assert_called_with(b"S1 2 B\n")
        with self.assertRaises(OSError):
            link.exchange_actuator("A")

    def test_legacy_reply_still_supports_propulsion(self):
        serial = Mock()
        port = serial.Serial.return_value
        port.write.side_effect = len
        port.read_until.return_value = b"OK1 1 0 0 0\n"
        link = ArduinoLink(serial, "test")
        self.assertEqual(link.exchange(0), (False, (0, 0)))
        self.assertFalse(link.supports_actuator)
