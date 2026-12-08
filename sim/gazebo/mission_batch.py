"""Seeded batch of full GPS-free missions in Gazebo, each scored against Gazebo truth.

For every seed it starts a fresh headless ``deploy/sim-session.sh --seed N`` (Gazebo, the
bridge, perception and a Simulation-only Pilot), runs the mission through Pilot's HTTP
routes with ``sim.gazebo.pilot_operator`` while recording Gazebo truth, stops the session
and scores the run with ``sim.gazebo.mission_score``. Autonomy drives only through Pilot,
under the same lease, heartbeat and STOP rules as the browser.

Run it inside the roboat-noble distrobox, with no other Gazebo session open:

    python3 -m sim.gazebo.mission_batch --first-seed 1 --runs 10

Each seed writes ``runs/gazebo/<batch>/seed-N/`` (session log, Gazebo files, Pilot
evidence, truth, boat maps, operator result, score); ``summary.json`` collects one row per seed.
The exit code is 0 only when every run passed.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import time

from sim.gazebo.course import DEFAULT_COURSE, DEFAULT_VEHICLE, layout, load_course, load_vehicle
from sim.gazebo.mission_score import latest_contacts, read_jsonl, score
from sim.gazebo.pilot_operator import PilotClient, run_mission

REPO = Path(__file__).resolve().parents[2]
DEFAULT_PASSWORD = Path.home() / ".config" / "roboat" / "sim-pilot-password"
STOP_TIMEOUT_S = 30


def start_session(seed, args, out):
    log = (out / "session.log").open("w", encoding="utf-8")
    command = [str(REPO / "deploy" / "sim-session.sh"), "--headless", "--seed", str(seed), "--port", str(args.port),
               "--course", str(args.course), "--password-file", str(args.password_file),
               "--output-dir", str(out / "gazebo"), "--evidence-dir", str(out / "evidence")]
    return subprocess.Popen(command, cwd=REPO, stdout=log, stderr=subprocess.STDOUT, start_new_session=True), log


def stop_session(process):
    """SIGTERM the session's process group; sim-session.sh and the launcher stop their children."""
    for sent in (signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(process.pid, sent)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=STOP_TIMEOUT_S)
            return
        except subprocess.TimeoutExpired:
            continue


def wait_for_pilot(client, process, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"Simulation session exited with code {process.returncode} before Pilot answered")
        try:
            return client.status()
        except (OSError, RuntimeError, ValueError):
            time.sleep(1)
    raise RuntimeError("Timed out waiting for Pilot")


def run_seed(seed, args, root, course, vehicle):
    out = root / f"seed-{seed}"
    out.mkdir(parents=True)
    process, log = start_session(seed, args, out)
    started = time.monotonic()
    error = None
    try:
        client = PilotClient("127.0.0.1", args.port, "")
        wait_for_pilot(client, process, args.startup_timeout)  # /api/status needs no password
        # Read only now: sim-session.sh makes the password file on first use.
        client.password = args.password_file.read_text(encoding="ascii").rstrip("\r\n")
        options = argparse.Namespace(output_dir=out / "gazebo", connect_timeout=args.startup_timeout,
                                     timeout=args.timeout, report_every=args.report_every, truth=out / "truth.jsonl",
                                     maps=out / "boat-maps.jsonl", calibrate=args.calibrate)
        result = run_mission(client, options)
    except (OSError, RuntimeError, ValueError) as exc:
        error = str(exc)
        result = {"error": error, "final": {}}
    finally:
        stop_session(process)
        log.close()
    (out / "operator.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    # A run the operator lost still leaves Pilot's evidence: score what it recorded.
    evidence = sorted((out / "evidence").glob("*.jsonl"), key=lambda path: path.stat().st_mtime)
    if not evidence or not (out / "truth.jsonl").exists():
        raise RuntimeError(error or "Pilot wrote no mission evidence")
    report = score(read_jsonl(evidence[-1]), read_jsonl(out / "truth.jsonl"), layout(course, seed),
                   vehicle, latest_contacts(out / "gazebo" / "contacts.jsonl"),
                   read_jsonl(out / "boat-maps.jsonl") if (out / "boat-maps.jsonl").exists() else ())
    if error:
        report["passed"] = False
        report["problems"].append(f"operator: {error}")
    report["seed"] = seed
    report["wall_seconds"] = round(time.monotonic() - started, 1)
    (out / "score.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def row(report):
    times = {segment["task"]: segment["seconds"] for segment in report.get("segments", ())
             if segment["outcome"] != "skipped"}
    estimate = (report.get("estimate") or {}).get("all") or {}
    mapped = report.get("map") or {}
    return {
        "seed": report["seed"], "passed": report["passed"], "problems": report.get("problems"),
        "outcome": report.get("outcome"), "seconds": report.get("seconds"), "task_seconds": times,
        "contacts": len(report.get("contacts") or ()), "minimum_clearance_m": report.get("minimum_clearance_m"),
        "dock_distance_m": report.get("dock_distance_m"),
        "max_position_error_m": (estimate.get("position_m") or {}).get("max"),
        "max_heading_error_deg": (estimate.get("heading_deg") or {}).get("max"),
        "max_buoy_error_m": max((buoy["error_m"] for buoy in mapped.get("buoys", ()) if buoy["error_m"] is not None),
                                default=None),
        "spurious_tracks": len(mapped.get("spurious", ())),
    }


def aggregate(rows):
    passed = [row for row in rows if row["passed"]]
    def stats(values):
        values = [value for value in values if value is not None]
        return {"mean": round(statistics.fmean(values), 2), "max": max(values)} if values else None
    tasks = sorted({task for row in passed for task in row["task_seconds"]})
    return {
        "runs": len(rows), "passed": len(passed),
        "seconds": stats(row["seconds"] for row in passed),
        "task_seconds": {task: stats(row["task_seconds"].get(task) for row in passed) for task in tasks},
        "max_position_error_m": stats(row["max_position_error_m"] for row in rows),
        "max_heading_error_deg": stats(row["max_heading_error_deg"] for row in rows),
        "minimum_clearance_m": min((row["minimum_clearance_m"] for row in rows if row["minimum_clearance_m"] is not None),
                                   default=None),
        "dock_distance_m": stats(row["dock_distance_m"] for row in passed),
    }


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--first-seed", type=int, default=1)
    parser.add_argument("--runs", type=int, default=10)
    parser.add_argument("--output-dir", type=Path, default=REPO / "runs" / "gazebo",
                        help="each batch makes a timestamped folder here (default: runs/gazebo, ignored by git)")
    parser.add_argument("--password-file", type=Path, default=DEFAULT_PASSWORD)
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--course", type=Path, default=DEFAULT_COURSE)
    parser.add_argument("--vehicle", type=Path, default=DEFAULT_VEHICLE)
    parser.add_argument("--timeout", type=float, default=600, help="mission seconds before the operator gives up")
    parser.add_argument("--startup-timeout", type=float, default=180)
    parser.add_argument("--calibrate", type=float, default=60,
                        help="seconds of quiet gyro Pilot reads before each start (0 starts at once)")
    parser.add_argument("--report-every", type=float, default=15.0)
    args = parser.parse_args(argv)
    if not 1 <= args.runs <= 1000 or not 0 <= args.first_seed <= args.first_seed + args.runs - 1 < 2**31 - 1:
        parser.error("Provide 1 to 1000 runs with nonnegative 31-bit seeds")
    return args


def main(argv=None):
    args = parse_args(argv)
    course, vehicle = load_course(args.course), load_vehicle(args.vehicle)
    root = args.output_dir / datetime.now().strftime("%Y%m%d-%H%M%S")
    root.mkdir(parents=True)
    rows = []
    for seed in range(args.first_seed, args.first_seed + args.runs):
        try:
            report = run_seed(seed, args, root, course, vehicle)
        except (OSError, RuntimeError, ValueError, KeyError) as exc:
            report = {"seed": seed, "passed": False, "problems": [f"run failed: {exc}"]}
        rows.append(row(report))
        print(json.dumps(rows[-1]), flush=True)
        (root / "summary.json").write_text(json.dumps({"aggregate": aggregate(rows), "runs": rows}, indent=2) + "\n",
                                           encoding="utf-8")
    print(json.dumps(aggregate(rows), indent=2))
    print(f"Batch folder: {root}")
    return 0 if all(row["passed"] for row in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
