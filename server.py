"""Serve the local pilot page and relay its commands to the Arduino over USB."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import secrets
import threading
import time

from gate import GateSimulation


WEB = Path(__file__).resolve().parent / "web"
PAGES = {
    "/": ("index.html", "text/html"),
    "/app.js": ("app.js", "text/javascript"),
    "/bindings.js": ("bindings.js", "text/javascript"),
    "/style.css": ("style.css", "text/css"),
}
BROWSER_TIMEOUT = 0.35
SERIAL_PERIOD = 0.05
SERIAL_TIMEOUT = 0.08
SERIAL_STALE = 0.25
STOP, ARM, DRIVE = range(3)
MOTOR_MODEL_AMPS = 30.0
MAX_BUDGET_AMPS = 2 * MOTOR_MODEL_AMPS
REPLY = re.compile(rb"OK1 ([0-9]{1,6}) ([01]) (-?[0-9]{1,3}) (-?[0-9]{1,3})\r?\n")


def mix(forward, turn, power, max_total_pwm=200, budget_amps=MAX_BUDGET_AMPS):
    left, right = forward + turn, forward - turn
    scale = max(1, abs(left), abs(right))
    limit = power * 255 // 100
    left, right = int(left * limit / scale), int(right * limit / scale)
    total = abs(left) + abs(right)
    # This is an open-loop PWM allocation model. Real current is unmeasured.
    budget = min(max_total_pwm * 255 // 100, int(budget_amps * 255 / MOTOR_MODEL_AMPS))
    if total > budget:
        left, right = int(left * budget / total), int(right * budget / total)
    return left, right


class Rejected(Exception):
    def __init__(self, status, message):
        self.status = status
        self.message = message


class Control:
    def __init__(self, max_power, simulated, max_total_pwm=None, budget_amps=MAX_BUDGET_AMPS):
        self.max_power = max_power
        self.max_total_pwm = 2 * max_power if max_total_pwm is None else max_total_pwm
        self.max_budget_amps = budget_amps
        self.budget_amps = budget_amps
        self.simulated = simulated
        self.code = secrets.token_hex(5).upper()
        self.lock = threading.Lock()
        self.lease = None
        self.deadline = 0.0
        self.sequence = 0
        self.target = (0, 0)
        self.last_ack = None
        self.firmware_armed = False
        self.applied = (0, 0)
        self.gate = None

    def _disarm(self, reason="Stopped by the pilot."):
        self.lease = None
        self.target = (0, 0)
        if self.gate is not None:
            self.gate.navigator.abort(reason)

    def _check_deadlines(self):
        now = time.monotonic()
        if self.last_ack is not None and now - self.last_ack >= SERIAL_STALE:
            self.last_ack = None
            self.firmware_armed = False
            self.applied = (0, 0)
            self._disarm("Motor link timed out.")
        if self.lease is not None and now >= self.deadline:
            self._disarm("Pilot link timed out. Run stopped.")

    def _status(self):
        online = self.last_ack is not None
        estimated_left = abs(self.applied[0]) * MOTOR_MODEL_AMPS / 255
        estimated_right = abs(self.applied[1]) * MOTOR_MODEL_AMPS / 255
        return {
            "online": online,
            "armed": self.lease is not None,
            "firmware_armed": self.firmware_armed,
            "left": self.applied[0],
            "right": self.applied[1],
            "max_power": self.max_power,
            "max_total_pwm": self.max_total_pwm,
            "motor_model_amps": MOTOR_MODEL_AMPS,
            "max_budget_amps": self.max_budget_amps,
            "budget_amps": self.budget_amps,
            "estimated_amps_left": round(estimated_left, 2) if online else None,
            "estimated_amps_right": round(estimated_right, 2) if online else None,
            "estimated_amps_total": round(estimated_left + estimated_right, 2) if online else None,
            "simulated": self.simulated,
            "gate": self.gate.status() if self.gate is not None else None,
        }

    def status(self):
        with self.lock:
            self._check_deadlines()
            return self._status()

    def arm(self, gate=False):
        with self.lock:
            self._check_deadlines()
            if gate and not self.simulated:
                raise Rejected(409, "Gate practice requires simulation mode.")
            if self.last_ack is None:
                raise Rejected(503, "Waiting for the Arduino.")
            if self.lease is not None or self.firmware_armed:
                raise Rejected(409, "Controls are busy. Wait for neutral or press Stop.")
            self.lease = secrets.token_urlsafe(18)
            self.deadline = time.monotonic() + BROWSER_TIMEOUT
            self.sequence = 0
            self.gate = GateSimulation() if gate else None
            return {**self._status(), "lease": self.lease}

    def drive(self, body):
        sequence = body.get("seq")
        forward, turn, power = (body.get(key) for key in ("forward", "turn", "power"))
        total_pwm = body.get("total_pwm", self.max_total_pwm)
        budget_amps = body.get("budget_amps", self.max_budget_amps)
        if (
            type(sequence) is not int
            or not 1 <= sequence <= 2**53 - 1
            or any(
                type(axis) not in (int, float)
                or not -1 <= axis <= 1
                for axis in (forward, turn)
            )
            or type(power) is not int
            or not 0 <= power <= 100
            or type(total_pwm) is not int
            or not 0 <= total_pwm <= 200
            or type(budget_amps) not in (int, float)
            or not 0 <= budget_amps <= MAX_BUDGET_AMPS
        ):
            raise Rejected(400, "Invalid drive command.")
        with self.lock:
            self._check_deadlines()
            if self.lease is None or self.lease != body.get("lease"):
                raise Rejected(409, "Control ended. Arm again to drive.")
            if sequence <= self.sequence:
                # A delayed packet can never undo a newer neutral command.
                return self._status()
            self.sequence = sequence
            if self.gate is not None:
                if forward or turn:
                    self._disarm("Manual input stopped the gate run. Arm again to steer.")
                else:
                    self.deadline = time.monotonic() + BROWSER_TIMEOUT
                return self._status()
            self.budget_amps = min(budget_amps, self.max_budget_amps)
            self.target = mix(
                forward, turn, min(power, self.max_power),
                min(total_pwm, self.max_total_pwm), self.budget_amps,
            )
            self.deadline = time.monotonic() + BROWSER_TIMEOUT
            return self._status()

    def stop(self):
        with self.lock:
            self._check_deadlines()
            self._disarm()
            return self._status()

    def serial_target(self):
        with self.lock:
            self._check_deadlines()
            if self.gate is not None and self.firmware_armed and self.lease and self.sequence:
                forward, turn = self.gate.update(time.monotonic(), self.applied)
                if not self.gate.navigator.active:
                    self._disarm()
                else:
                    self.budget_amps = self.max_budget_amps
                    self.target = mix(
                        forward, turn, self.max_power, self.max_total_pwm, self.budget_amps,
                    )
            return self.lease, self.target

    def serial_feedback(self, lease, enabled, outputs):
        with self.lock:
            self._check_deadlines()
            self.last_ack = time.monotonic()
            self.firmware_armed = enabled
            self.applied = outputs
            if lease is not None and not enabled and self.lease == lease:
                self._disarm("Motor controller disarmed.")

    def serial_lost(self):
        with self.lock:
            self.last_ack = None
            self.firmware_armed = False
            self.applied = (0, 0)
            self._disarm("Motor link disconnected.")


class ArduinoLink:
    def __init__(self, serial_module, port):
        self.port = serial_module.Serial(
            port, 115200, timeout=SERIAL_TIMEOUT, write_timeout=SERIAL_TIMEOUT
        )
        self.message_id = 0

    def exchange(self, mode, outputs=(0, 0)):
        self.message_id = self.message_id % 999999 + 1
        frame = f"B1 {self.message_id} {mode} {outputs[0]} {outputs[1]}\n".encode("ascii")
        if self.port.write(frame) != len(frame):
            raise OSError("Incomplete Arduino write.")
        match = REPLY.fullmatch(self.port.read_until(b"\n", size=48))
        if match is None:
            raise OSError("No valid Arduino reply.")
        message_id, enabled, left, right = map(int, match.groups())
        if (
            message_id != self.message_id
            or not all(-255 <= pwm <= 255 for pwm in (left, right))
            or (mode == STOP and enabled)
            or (mode != DRIVE and (left or right))
            or (not enabled and (left or right))
        ):
            raise OSError("Unexpected Arduino reply.")
        return bool(enabled), (left, right)

    def close(self):
        self.port.close()


class SimulatedLink:
    def __init__(self):
        self.enabled = False

    def exchange(self, mode, outputs=(0, 0)):
        if mode != DRIVE:
            self.enabled = mode == ARM
        return self.enabled, outputs if self.enabled else (0, 0)

    def close(self):
        pass


def run_link(control, done, serial_module, port):
    last_error = None
    while not done.is_set():
        link = None
        try:
            if control.simulated:
                link = SimulatedLink()
            else:
                link = ArduinoLink(serial_module, port)
                # Opening a classic Uno/Nano USB port can reset the board.
                if done.wait(2.2):
                    return
                link.port.reset_input_buffer()

            hardware_lease = None
            enabled = False
            while not done.is_set():
                started = time.monotonic()
                lease, target = control.serial_target()
                if lease is None or (enabled and lease != hardware_lease):
                    mode, outputs = STOP, (0, 0)
                elif lease != hardware_lease:
                    mode, outputs = ARM, (0, 0)
                else:
                    mode, outputs = DRIVE, target
                enabled, applied = link.exchange(mode, outputs)
                if last_error is not None:
                    print("Arduino link restored. Arm again to drive.", flush=True)
                    last_error = None
                hardware_lease = lease if enabled else None
                control.serial_feedback(lease if mode != STOP else None, enabled, applied)
                done.wait(max(0.0, SERIAL_PERIOD - (time.monotonic() - started)))
        except OSError as error:
            if str(error) != last_error:
                print(f"Arduino link unavailable ({error})", flush=True)
                last_error = str(error)
        finally:
            control.serial_lost()
            if link is not None:
                try:
                    link.exchange(STOP)
                except OSError:
                    pass
                try:
                    link.close()
                except OSError:
                    pass
        done.wait(1)


class PilotHandler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(0.8)

    def log_message(self, *_args):
        pass

    def reply(self, status, data, content_type="application/json"):
        if not isinstance(data, bytes):
            data = json.dumps(data).encode("utf-8")
        try:
            self.send_response(status)
            self.send_header("Content-Type", f"{content_type}; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header(
                "Content-Security-Policy",
                "default-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'",
            )
            self.end_headers()
            self.wfile.write(data)
        except OSError:
            # The pilot may have released a control and canceled this request.
            pass

    def do_GET(self):
        if self.path == "/api/status":
            self.reply(200, self.server.control.status())
        elif self.path in PAGES:
            filename, kind = PAGES[self.path]
            self.reply(200, (WEB / filename).read_bytes(), kind)
        else:
            self.reply(404, {"error": "Page not found."})

    def do_POST(self):
        control = self.server.control
        if self.path not in ("/api/arm", "/api/drive", "/api/stop", "/api/gate"):
            self.reply(404, {"error": "Page not found."})
            return
        code = self.headers.get("X-Boat-Code", "")
        if not code.isascii() or not secrets.compare_digest(code, control.code):
            self.reply(401, {"error": "Enter the pilot code printed on the onboard computer."})
            return
        try:
            if self.path == "/api/stop":
                result = control.stop()
            elif self.path in ("/api/arm", "/api/gate"):
                result = control.arm(gate=self.path == "/api/gate")
            else:
                result = control.drive(self.read_drive())
        except Rejected as error:
            self.reply(error.status, {"error": error.message})
        else:
            self.reply(200, result)

    def read_drive(self):
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 512 or self.headers.get_content_type() != "application/json":
                raise ValueError
            body = json.loads(self.rfile.read(size))
            if not isinstance(body, dict):
                raise ValueError
            return body
        except (ValueError, RecursionError, OSError) as error:
            raise Rejected(400, "Invalid drive command.") from error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--serial", metavar="PORT", help="Arduino USB device, e.g. COM5")
    mode.add_argument("--simulate", action="store_true", help="no Arduino or drivers")
    mode.add_argument("--list-ports", action="store_true", help="list all USB serial ports")
    parser.add_argument("--bind", default="127.0.0.1", help="local Wi-Fi IPv4 address")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--max-power", type=int, default=100, metavar="PERCENT")
    parser.add_argument(
        "--max-total-pwm", type=int, metavar="SUM_PERCENT",
        help="combined absolute PWM percentage ceiling, 0 to 200, default twice --max-power",
    )
    parser.add_argument(
        "--budget-amps", type=float, default=MAX_BUDGET_AMPS, metavar="AMPS",
        help="combined estimated current budget, 0 to 60 A; 60 permits full PWM on both motors",
    )
    args = parser.parse_args()
    if not 1 <= args.max_power <= 100:
        parser.error("--max-power must be between 1 and 100")
    if args.max_total_pwm is not None and not 0 <= args.max_total_pwm <= 200:
        parser.error("--max-total-pwm must be between 0 and 200")
    if not 0 <= args.budget_amps <= MAX_BUDGET_AMPS:
        parser.error("--budget-amps must be between 0 and 60")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")

    serial_module = None
    if not args.simulate:
        try:
            import serial as serial_module
            from serial.tools import list_ports
        except ImportError:
            parser.error("install pySerial with: python -m pip install -r requirements.txt")
        if args.list_ports:
            ports = sorted(list_ports.comports())
            for port in ports:
                print(f"{port.device}  {port.description}")
            if not ports:
                print("No serial ports found.")
            return

    control = Control(args.max_power, args.simulate, args.max_total_pwm, args.budget_amps)
    done = threading.Event()
    with ThreadingHTTPServer((args.bind, args.port), PilotHandler) as server:
        server.control = control
        pilot_url = f"http://{args.bind}:{args.port}"
        print(f"Pilot page  {pilot_url}", flush=True)
        print(f"Pilot code  {control.code}", flush=True)
        worker = threading.Thread(
            target=run_link, args=(control, done, serial_module, args.serial), daemon=True
        )
        worker.start()
        try:
            server.serve_forever(poll_interval=0.1)
        except KeyboardInterrupt:
            pass
        finally:
            control.stop()
            done.set()
            worker.join(timeout=1)


if __name__ == "__main__":
    main()
