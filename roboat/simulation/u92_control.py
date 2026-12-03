"""Offline U92 operator-control fixture; emits simulated normalized percentages only.

Examples (no serial, board pins, or ESC pulse output):
  python -m roboat.simulation.u92_control --help
  python -m roboat.simulation.u92_control --forward 0.7 --turn 0.1
  python -m roboat.simulation.u92_control --forward 0.7 --duration 0.5 --timeout 0.25

The exact ESC model/mode/neutral and board pinout are unverified. This fixture
cannot produce hardware commands and must not be treated as a wiring profile.
"""

import argparse
import json
from math import isfinite

from roboat.core.drive_math import mix


def simulated_percent(pair):
    """Convert mix's signed 0..255 allocation to labeled simulated percentages."""
    return [round(max(-100.0, min(100.0, value * 100 / 255)), 2) for value in pair]


class U92ControlFixture:
    """Small deterministic joystick fixture with explicit session and timeout STOP."""

    def __init__(self, timeout_seconds=0.5):
        if not isfinite(timeout_seconds) or timeout_seconds <= 0:
            raise ValueError("Timeout must be a finite positive number of seconds.")
        self.timeout_seconds = float(timeout_seconds)
        self.active = False
        self.last_input_seconds = None
        self.output = (0, 0)

    def start(self):
        """Start a fresh neutral session; previous input never carries across restart."""
        self.active = True
        self.last_input_seconds = None
        self.output = (0, 0)
        return self._result("neutral")

    def step(self, now, forward, turn=0.0, power=100.0):
        if not self.active:
            raise RuntimeError("Control session is stopped; call start() to restart.")
        if not isfinite(now) or now < 0:
            raise ValueError("Time must be finite and non-negative.")
        if any(not isfinite(value) for value in (forward, turn, power)):
            raise ValueError("Joystick values must be finite.")
        if not 0 <= power <= 100:
            raise ValueError("Power must be between 0 and 100 percent.")
        if self.last_input_seconds is not None and now < self.last_input_seconds:
            raise ValueError("Input time cannot move backwards.")
        if self.last_input_seconds is not None and now >= self.last_input_seconds + self.timeout_seconds:
            return self.tick(now)
        self.last_input_seconds = now
        # mix is the existing pure signed thrust allocator; inputs are normalized.
        self.output = mix(max(-1, min(1, forward)), max(-1, min(1, turn)), power)
        return self._result("joystick")

    def tick(self, now):
        """Advance simulated time and force neutral after joystick heartbeat timeout."""
        if not isfinite(now) or now < 0:
            raise ValueError("Time must be finite and non-negative.")
        if self.last_input_seconds is not None and now < self.last_input_seconds:
            raise ValueError("Input time cannot move backwards.")
        if not self.active:
            return self._result("stopped")
        if self.last_input_seconds is not None and now >= self.last_input_seconds + self.timeout_seconds:
            self.output = (0, 0)
            self.active = False
            return self._result("timeout_stop")
        return self._result("neutral" if self.last_input_seconds is None else "holding")

    def stop(self):
        self.active = False
        self.output = (0, 0)
        return self._result("stop")

    def _result(self, state):
        return {"state": state, "output_label": "simulated normalized U92 percent",
                "thrust_percent": simulated_percent(self.output),
                "hardware_output": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--forward", type=float, default=0.0, help="normalized joystick axis, -1..1")
    parser.add_argument("--turn", type=float, default=0.0, help="normalized joystick axis, -1..1")
    parser.add_argument("--power", type=float, default=100.0, help="allocation limit, 0..100 percent")
    parser.add_argument("--timeout", type=float, default=0.5, help="no-input STOP timeout in seconds")
    parser.add_argument("--duration", type=float, default=0.0, help="simulate input then silence for this many seconds")
    args = parser.parse_args()
    try:
        if not isfinite(args.duration) or args.duration < 0:
            raise ValueError("Duration must be finite and non-negative.")
        fixture = U92ControlFixture(args.timeout)
        rows = [fixture.start(), fixture.step(0, args.forward, args.turn, args.power)]
        if args.duration:
            rows.append(fixture.tick(args.duration))
        rows.append(fixture.stop())
        for row in rows:
            print(json.dumps(row))
    except (ValueError, RuntimeError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
