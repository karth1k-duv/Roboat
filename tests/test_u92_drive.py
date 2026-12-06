import unittest
from unittest.mock import Mock

from fake_gazebo import FakeGazebo
from server import ArduinoLink, Control, DRIVE, Rejected, GazeboLink


def armed_control():
    control = Control(100, simulated=True, pilot_password="test-Password")
    control.serial_feedback(None, False, (0, 0))
    lease = control.arm()["lease"]
    control.serial_feedback(lease, True, (0, 0))
    return control, lease


def drive(control, lease, seq, **extra):
    return control.drive({"lease": lease, "seq": seq, "forward": 1, "turn": 0, "power": 50, **extra})


class MotorSelectionTest(unittest.TestCase):
    def test_selection_zeroes_the_unselected_set(self):
        control, lease = armed_control()
        state = drive(control, lease, 1, motors="all")
        self.assertGreater(state["requested_left_pwm"], 0)
        self.assertGreater(state["requested_u92_left_pwm"], 0)
        state = drive(control, lease, 2, motors="minn_kota")
        self.assertGreater(state["requested_left_pwm"], 0)
        self.assertEqual((state["requested_u92_left_pwm"], state["requested_u92_right_pwm"]), (0, 0))
        state = drive(control, lease, 3, motors="u92")
        self.assertEqual((state["requested_left_pwm"], state["requested_right_pwm"]), (0, 0))
        self.assertGreater(state["requested_u92_right_pwm"], 0)

    def test_split_uses_u92_for_forward_and_minn_kotas_for_turning(self):
        control, lease = armed_control()
        state = drive(control, lease, 1, motors="split")
        self.assertEqual((state["requested_left_pwm"], state["requested_right_pwm"]), (0, 0))
        self.assertGreater(state["requested_u92_left_pwm"], 0)
        self.assertEqual(state["requested_u92_left_pwm"], state["requested_u92_right_pwm"])
        state = control.drive({"lease": lease, "seq": 2, "forward": 0, "turn": 1, "power": 50, "motors": "split"})
        self.assertEqual((state["requested_u92_left_pwm"], state["requested_u92_right_pwm"]), (0, 0))
        self.assertGreater(state["requested_left_pwm"], 0)
        self.assertEqual(state["requested_left_pwm"], -state["requested_right_pwm"])

    def test_balances_are_independent(self):
        control, lease = armed_control()
        state = drive(control, lease, 1, trim=20, u92_trim=-20)
        self.assertLess(state["requested_right_pwm"], state["requested_left_pwm"])
        self.assertLess(state["requested_u92_left_pwm"], state["requested_u92_right_pwm"])

    def test_rejects_unknown_selection_and_bad_balance(self):
        control, lease = armed_control()
        for extra in ({"motors": "both"}, {"u92_trim": 31}, {"u92_trim": "5"}):
            with self.subTest(extra=extra), self.assertRaises(Rejected):
                drive(control, lease, 1, **extra)

    def test_stop_returns_u92_to_neutral(self):
        control, lease = armed_control()
        drive(control, lease, 1, motors="u92")
        state = control.stop()
        self.assertEqual((state["requested_u92_left_pwm"], state["requested_u92_right_pwm"]), (0, 0))


class U92LinkTest(unittest.TestCase):
    def link(self, *replies):
        serial = Mock()
        port = serial.Serial.return_value
        port.write.side_effect = len
        port.read_until.side_effect = list(replies)
        return ArduinoLink(serial, "COM1"), port

    def test_new_firmware_advertises_u92_and_echoes_values(self):
        link, port = self.link(b"OK1 1 1 40 40 S1 U1\r\n", b"OKU 2 30 -30\r\n")
        self.assertEqual(link.exchange(DRIVE, (40, 40)), (True, (40, 40)))
        self.assertTrue(link.supports_u92)
        self.assertEqual(link.exchange_u92((30, -30)), (30, -30))
        self.assertEqual(port.write.call_args.args[0], b"U1 2 30 -30\n")

    def test_old_firmware_never_receives_u92_frames(self):
        link, _ = self.link(b"OK1 1 0 0 0 S1\r\n")
        link.exchange(0)
        self.assertFalse(link.supports_u92)

    def test_mismatched_u92_reply_is_an_error(self):
        link, _ = self.link(b"OK1 1 1 0 0 S1 U1\n", b"OKU 9 0 0\n")
        link.exchange(DRIVE, (0, 0))
        with self.assertRaises(OSError):
            link.exchange_u92((0, 0))

    def test_minn_kota_reply_cannot_report_thrust_on_neutral_channel(self):
        link, _ = self.link(b"OK1 1 1 17 40 S1 U1\n")
        with self.assertRaisesRegex(OSError, "Unexpected Arduino reply"):
            link.exchange(DRIVE, (0, 40))

    def test_simulated_link_holds_neutral_until_enabled(self):
        link = GazeboLink(FakeGazebo())
        self.assertEqual(link.exchange_u92((50, 50)), (0, 0))
        link.exchange(1)
        self.assertEqual(link.exchange_u92((50, 50)), (50, 50))


if __name__ == "__main__":
    unittest.main()
