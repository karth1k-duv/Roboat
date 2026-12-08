"""Scripted Ground Control operator for Gazebo runs, using the same HTTP routes as the browser.

It arms Pilot, keeps the operator link alive with drive packets, and either holds a
fixed manual drive (thruster sign checks) or starts the GPS-free mission and sends its
heartbeat until the mission ends. Pilot keeps every safety rule: this is only a client.

    python3 -m sim.gazebo.pilot_operator --password-file PATH drive --forward 0.3 --seconds 8
    python3 -m sim.gazebo.pilot_operator --password-file PATH mission --timeout 600 --truth truth.jsonl

Gazebo's pose file and perception's map file hold only the latest record, so
``mission --truth PATH --maps PATH`` samples them in the background and writes every new
one there for ``sim.gazebo.mission_score``.

Run it only against a Simulation-only Pilot (server.py --simulate --simulation-only).
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import http.client
import json
import os
from pathlib import Path
import sys
import threading
import time

from roboat.core.map_snapshot import read_map_record
from roboat.simulation.gazebo_bridge import DEFAULT_OUTPUT
from sim.gazebo.mission_score import truth_row

# Where deploy/sim-session.sh points the bridge: ROBOAT_GAZEBO_OUTPUT, else the user runtime directory.
SESSION_OUTPUT = (Path(os.environ["ROBOAT_GAZEBO_OUTPUT"]) if os.environ.get("ROBOAT_GAZEBO_OUTPUT")
                  else Path(os.environ["XDG_RUNTIME_DIR"]) / "roboat-gazebo" if os.environ.get("XDG_RUNTIME_DIR")
                  else DEFAULT_OUTPUT)

DRIVE_PERIOD_S = 0.1  # The browser sends drive packets well inside Pilot's 0.35 s lapse.
HEARTBEAT_PERIOD_S = 0.25
RECORD_PERIOD_S = 0.02  # Faster than the bridge's pose and perception's map rates, so none is missed.


class PilotClient:
    def __init__(self, host, port, password):
        self.host, self.port, self.password = host, port, password
        self.origin = f"http://{host}:{port}"
        self.lease = None
        self.sequence = 0

    def request(self, method, path, body=None, *, lease=False):
        headers = {"Origin": self.origin, "X-Pilot-Password": self.password}
        data = None
        if body is not None:
            data = json.dumps(body).encode()
            headers["Content-Type"] = "application/json"
        if lease and self.lease:
            headers["X-Pilot-Lease"] = self.lease
        connection = http.client.HTTPConnection(self.host, self.port, timeout=3)
        try:
            connection.request(method, path, body=data, headers=headers)
            response = connection.getresponse()
            payload = json.loads(response.read() or b"{}")
        finally:
            connection.close()
        if response.status != 200:
            raise RuntimeError(f"{method} {path}: {response.status} {payload.get('error', payload)}")
        return payload

    def status(self):
        return self.request("GET", "/api/status")

    def drive(self, forward=0.0, turn=0.0, power=50, motors="all"):
        self.sequence += 1
        return self.request("POST", "/api/drive", {"seq": self.sequence, "lease": self.lease, "forward": forward,
                                                   "turn": turn, "power": power, "motors": motors})

    def stop(self):
        try:
            self.request("POST", "/api/stop", {})
        finally:
            self.lease = None


def wait_for(predicate, timeout, period=0.2, what="condition"):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(period)
    raise RuntimeError(f"Timed out waiting for {what}")


@contextmanager
def armed(client, connect_timeout):
    """Arm after Gazebo is connected, send one neutral packet, and always STOP on exit."""
    def connected():
        simulator = client.status().get("simulator") or {}
        return simulator.get("connected") and simulator.get("commands")
    wait_for(connected, connect_timeout, 0.5, "Simulation · Gazebo with commands")
    client.lease = client.request("POST", "/api/arm", {})["lease"]
    try:
        wait_for(lambda: client.drive()["firmware_armed"], 5, DRIVE_PERIOD_S, "the Gazebo link to arm")
        yield client
    finally:
        client.stop()


def pose(output_dir):
    record = read_map_record(Path(output_dir) / "pose.jsonl")
    if record is None:
        return None
    x, y, _ = record.data["position_m"]
    return {"east_m": round(x, 3), "north_m": round(y, 3), "heading_deg": round(record.data["heading_deg"], 2),
            "forward_speed_mps": round(record.data["forward_speed_mps"], 3)}


class LatestRecorder:
    """Append every new record of one of the bridge's latest-only files while the mission runs."""

    source_name = kind = None

    def __init__(self, output_dir, path):
        self.source = Path(output_dir) / self.source_name
        self.path = path
        self.samples = 0
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self.run, name=f"record-{self.kind}", daemon=True)

    def __enter__(self):
        if self.path is not None:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.stream = self.path.open("w", encoding="utf-8")
            self.thread.start()
        return self

    def __exit__(self, *exc):
        if self.path is not None:
            self.stopping.set()
            self.thread.join()
            self.stream.close()

    def run(self):
        last = None
        while not self.stopping.wait(RECORD_PERIOD_S):
            record = read_map_record(self.source)
            if record is None or not record.valid or record.kind != self.kind or record.sequence == last:
                continue
            last = record.sequence
            try:
                row = self.row(record)
            except (KeyError, TypeError, ValueError):
                continue
            self.stream.write(json.dumps(row) + "\n")
            self.samples += 1
        self.stream.flush()


class TruthRecorder(LatestRecorder):
    """Gazebo's true hull pose (pose.jsonl), for sim.gazebo.mission_score."""

    source_name, kind = "pose.jsonl", "pose"

    def row(self, record):
        return truth_row(record.capture_seconds, record.data)


class MapRecorder(LatestRecorder):
    """Perception's boat maps (boat-map.jsonl), to score buoy ranges and bearings against truth."""

    source_name, kind = "boat-map.jsonl", "boat_map"

    def row(self, record):
        return {"t": record.capture_seconds, "sequence": record.sequence, "inputs": record.data.get("inputs"),
                "objects": record.data["objects"]}


def run_drive(client, args):
    with armed(client, args.connect_timeout):
        start = pose(args.output_dir)
        end_at = time.monotonic() + args.seconds
        applied = None
        while time.monotonic() < end_at:
            reply = client.drive(args.forward, args.turn, args.power, args.motors)
            applied = {key: reply[key] for key in ("left", "right", "u92_left", "u92_right",
                                                    "requested_left_pwm", "requested_right_pwm")}
            time.sleep(DRIVE_PERIOD_S)
        client.drive()
        end = pose(args.output_dir)
    return {"mode": "drive", "forward": args.forward, "turn": args.turn, "power": args.power,
            "motors": args.motors, "seconds": args.seconds, "last_status": applied, "start": start, "end": end}


def wait_for_gyro(client, seconds):
    """Hold neutral until Pilot has read seconds of quiet gyro for the bias calibration."""
    deadline = time.monotonic() + seconds + 30
    quiet = 0.0
    while time.monotonic() < deadline:
        client.drive()
        quiet = client.request("GET", "/api/gcs/mission/state").get("gyro_quiet_s") or 0.0
        if quiet >= seconds:
            break
        time.sleep(HEARTBEAT_PERIOD_S)
    return quiet


def run_mission(client, args):
    calibrate = getattr(args, "calibrate", 0)
    with armed(client, args.connect_timeout):
        quiet = wait_for_gyro(client, calibrate) if calibrate > 0 else None
        with TruthRecorder(args.output_dir, args.truth) as truth, MapRecorder(args.output_dir, args.maps) as maps:
            return {**mission_until_done(client, args, truth, maps), "gyro_quiet_s": quiet}


def mission_until_done(client, args, truth, maps):
    client.drive()
    state = client.request("POST", "/api/gcs/mission/start", {"gps_free": True}, lease=True)
    token = state["heartbeat_token"]
    started = time.monotonic()
    last_print = 0.0
    trace = []
    while time.monotonic() - started < args.timeout:
        client.drive()
        state = client.request("POST", "/api/gcs/mission/heartbeat", {"heartbeat_token": token})
        now = time.monotonic()
        if now - last_print >= args.report_every:
            last_print = now
            row = {"t_s": round(now - started, 1), "status": state.get("status"), "task": state.get("task"),
                   "phase": state.get("phase"), "command": state.get("command_status"),
                   "reason": state.get("reason") or state.get("command_reason"), "pose": pose(args.output_dir)}
            trace.append(row)
            print(json.dumps(row), file=sys.stderr, flush=True)
        if not state.get("active", False):
            break
        time.sleep(HEARTBEAT_PERIOD_S)
    final = client.request("GET", "/api/gcs/mission/state")
    return {"mode": "mission", "seconds": round(time.monotonic() - started, 1), "final": final,
            "end_pose": pose(args.output_dir), "truth_samples": truth.samples, "map_samples": maps.samples, "trace": trace}


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--password-file", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, default=SESSION_OUTPUT,
                        help="the Gazebo bridge output directory (default: where sim-session.sh writes it)")
    parser.add_argument("--connect-timeout", type=float, default=60)
    modes = parser.add_subparsers(dest="mode", required=True)
    drive = modes.add_parser("drive", help="hold one manual drive command")
    drive.add_argument("--forward", type=float, default=0.0)
    drive.add_argument("--turn", type=float, default=0.0)
    drive.add_argument("--power", type=int, default=50)
    drive.add_argument("--motors", default="all", choices=("all", "minn_kota", "u92", "split"))
    drive.add_argument("--seconds", type=float, default=5.0)
    mission = modes.add_parser("mission", help="run the GPS-free mission until it ends")
    mission.add_argument("--timeout", type=float, default=600)
    mission.add_argument("--calibrate", type=float, default=60,
                         help="seconds of quiet gyro to wait for before the start (0 starts at once)")
    mission.add_argument("--report-every", type=float, default=5.0)
    mission.add_argument("--truth", type=Path, help="write every Gazebo pose during the mission to this file")
    mission.add_argument("--maps", type=Path, help="write every perception boat map during the mission to this file")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    password = args.password_file.read_text(encoding="ascii").rstrip("\r\n")
    client = PilotClient(args.host, args.port, password)
    result = run_drive(client, args) if args.mode == "drive" else run_mission(client, args)
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
