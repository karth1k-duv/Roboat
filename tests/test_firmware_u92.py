"""Static safety checks for the U92 ESC outputs in the Uno sketch.

The Uno compile (arduino-cli) is the build check; these guard the safety
ordering that a compile cannot see.
"""

from pathlib import Path
import re
import unittest

SKETCH = (Path(__file__).resolve().parents[1] / "BoatController" / "BoatController.ino").read_text(encoding="utf-8")


def body(name):
    match = re.search(r"\n[\w&<> ]+\b" + name + r"\([^)]*\) \{\n(.*?)\n\}\n", SKETCH, re.S)
    assert match, name
    return match.group(1)


class U92FirmwareTest(unittest.TestCase):
    def test_pins_neutral_and_span(self):
        self.assertIn("constexpr uint8_t U92_LEFT_PIN = 10;", SKETCH)
        self.assertIn("constexpr uint8_t U92_RIGHT_PIN = 11;", SKETCH)
        self.assertIn("constexpr int U92_NEUTRAL_US = 1500;", SKETCH)
        span = int(re.search(r"constexpr int U92_SPAN_US = (\d+);", SKETCH).group(1))
        self.assertLessEqual(span, 400)

    def test_neutral_is_written_before_each_esc_is_attached(self):
        setup = body("setup")
        for side in ("u92Left", "u92Right"):
            neutral = setup.index(f"{side}.writeMicroseconds(U92_NEUTRAL_US)")
            self.assertLess(neutral, setup.index(f"{side}.attach("))

    def test_disarm_and_watchdog_return_the_escs_to_neutral(self):
        self.assertIn("stopU92();", body("disarm"))
        stop = body("stopU92")
        self.assertIn("u92LeftValue = u92RightValue = 0;", stop)
        self.assertIn("updateU92();", stop)

    def test_u92_frames_cannot_move_a_disarmed_board(self):
        frame = body("handleU92Frame")
        self.assertIn("(!armed && (leftTarget != 0 || rightTarget != 0))", frame)
        handler = body("handleFrame")
        self.assertRegex(handler, r'"U1 ", 3\) == 0\) \{\n\s+if \(!handleU92Frame\(\)\) \{\n\s+disarm\(now\);')
        self.assertIn('F(" S1 U1")', SKETCH)

    def test_watchdog_disarms(self):
        self.assertRegex(body("loop"), r"armed && now - lastCommand >= SERIAL_WATCHDOG_MS\) \{\n\s+disarm\(now\);")

    def test_existing_pins_are_unchanged(self):
        self.assertIn("Motor left = {5, 7,", SKETCH)
        self.assertIn("Motor right = {6, 8,", SKETCH)
        self.assertIn("constexpr uint8_t SERVO_SIGNAL_PIN = 9;", SKETCH)


if __name__ == "__main__":
    unittest.main()
