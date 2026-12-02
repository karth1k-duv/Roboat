"""Record and replay seeded Gate and Slalom scenarios with no hardware imports."""

import argparse
from collections import Counter
from dataclasses import dataclass
import json
from math import atan2, cos, hypot, isfinite, pi, radians, sin
from pathlib import Path
from random import Random

from gate import GatePose, GateSimulation, advance_pose, yaw_error
from roboat.core.drive_math import mix
from roboat.core.records import Record, read_records, write_record


STEP = 0.05
CASES = {
    "gate": ("nominal", "missing_buoys", "narrow_gate", "invalid_range"),
    "slalom": ("nominal", "invalid_range", "wrong_side", "contact"),
}
PRACTICE_HULL = ("practice", 3.4, 1.0, "simulation_fixture")


@dataclass(frozen=True)
class Marker:
    x: float
    y: float
    label: str
    radius: float = 0.18

    def relative_to(self, pose):
        dx, dy = self.x - pose.x, self.y - pose.y
        return {
            "kind": "buoy", "label": self.label,
            "starboard_m": round(dx * cos(pose.heading) - dy * sin(pose.heading), 3),
            "ahead_m": round(dx * sin(pose.heading) + dy * cos(pose.heading), 3),
        }

    def clearance(self, pose, length, beam):
        local = self.relative_to(pose)
        side = max(0, abs(local["starboard_m"]) - beam / 2)
        along = max(0, abs(local["ahead_m"]) - length / 2)
        return hypot(side, along) - self.radius


def load_hull(path):
    if path is None:
        return PRACTICE_HULL
    data = json.loads(path.read_text(encoding="utf-8"))
    dimensions = (data["length_m"], data["beam_m"])
    if any(type(value) not in (float, int) or not isfinite(value) or value <= 0
           for value in dimensions):
        raise ValueError("Hull dimensions must be finite positive metres.")
    return data["profile_id"], *dimensions, data["verification"]


def gate_ticks(seed, case, length, beam):
    random = Random(seed)
    spacing = (beam / 2 + 0.18) if case == "narrow_gate" else 2.0
    markers = (Marker(-spacing, 0, "Green buoy"), Marker(spacing, 0, "Red buoy"))
    start = GatePose(random.uniform(0.8, 1.2), random.uniform(-9.3, -8.7),
                     radians(random.uniform(-11, -7)))
    trial = GateSimulation(dimensions=(length, beam), half_spacing=spacing, initial_pose=start,
                           current=random.uniform(-0.03, 0.06))
    applied = (0, 0)
    for tick in range(701):
        now = tick * STEP
        pair_available = case != "missing_buoys" or now < 1
        pose_valid = case != "invalid_range" or trial.navigator.phase != "crossing"
        demand = trial.update(now, applied, pair_available=pair_available, pose_available=pose_valid)
        applied = mix(*demand, 100)
        yield trial.pose, markers, {
            "phase": trial.navigator.phase, "message": trial.navigator.message,
            "target_pwm": list(applied), "pose_valid": pose_valid, "ranges_valid": pose_valid,
            "observed": trial.pair_visible and pose_valid,
        }
        if not trial.navigator.active:
            return


def slalom_ticks(seed, case, length, beam):
    random = Random(seed)
    markers = tuple(Marker(0, y, f"Buoy {index + 1}") for index, y in enumerate(range(0, 19, 6)))
    pose = GatePose(random.uniform(-0.16, 0.16), -6, 0)
    current = random.uniform(-0.03, 0.04)
    lane = max(1.25, beam / 2 + 0.55)
    applied = (0, 0)
    passed = 0
    for tick in range(901):
        previous = pose
        pose = advance_pose(pose, applied, STEP if tick else 0, current)
        contact = any(marker.clearance(pose, length, beam) <= 0 for marker in markers)
        valid = case != "invalid_range" or tick < 65
        phase, message = "slalom", "Following the alternating buoy route."
        if contact or not valid:
            phase = "aborted"
            message = "Hull touched a buoy." if contact else "Buoy range invalid. Run stopped."
        elif passed < len(markers) and previous.y < markers[passed].y <= pose.y:
            fraction = (markers[passed].y - previous.y) / (pose.y - previous.y)
            crossing = previous.x + fraction * (pose.x - previous.x)
            required_side = 1 if passed % 2 == 0 else -1
            if crossing * required_side < beam / 2 + markers[passed].radius:
                phase, message = "aborted", "Passed a buoy on the wrong side."
            else:
                passed += 1
        if phase != "aborted" and passed == len(markers) and pose.y >= markers[-1].y + length:
            phase, message = "complete", "All buoys passed and the entire hull cleared."
        elif phase != "aborted" and tick == 900:
            phase, message = "aborted", "Slalom time limit reached."
        lookahead = 1.4
        target = lane * cos(pi * (pose.y + lookahead) / 6)
        if case == "wrong_side":
            target = -target
        elif case == "contact":
            target = 0.0
        error = yaw_error(atan2(target - pose.x, lookahead) - pose.heading)
        turn = max(-0.60, min(0.60, 1.5 * error))
        applied = mix(0.51 * max(0, cos(error)), turn, 100) if phase == "slalom" else (0, 0)
        yield pose, markers, {
            "phase": phase, "message": message, "target_pwm": list(applied), "pose_valid": True,
            "ranges_valid": valid, "observed": valid, "passed": passed, "contact": contact,
        }
        if phase != "slalom":
            return


def course_records(run_id, revision, course, seed=0, case="nominal", hull=PRACTICE_HULL):
    if course not in CASES or case not in CASES[course]:
        raise ValueError(f"Unknown scenario for {course}: {case}")
    profile, length, beam, verification = hull
    ticks = gate_ticks if course == "gate" else slalom_ticks
    for sequence, (pose, markers, data) in enumerate(ticks(seed, case, length, beam)):
        if sequence == 0:
            yield Record(run_id, "course-sim", sequence, 0, revision, "course_setup", True, {
                "course": course, "case": case, "seed": seed, "hull_profile": profile,
                "hull_verification": verification, "length_m": length, "beam_m": beam,
                "markers": [marker.__dict__ for marker in markers],
            })
        yield Record(run_id, "course-sim", sequence + 1, sequence * STEP, revision, "course_tick", True, {
            **data, "x": pose.x, "y": pose.y, "heading": pose.heading,
            "clearance_m": round(min(marker.clearance(pose, length, beam) for marker in markers), 3),
            "objects": [marker.relative_to(pose) for marker in markers] if data["observed"] else [],
        })


def load_course(records):
    records = iter(records)
    setup = next(records, None)
    if setup is None or setup.kind != "course_setup" or not setup.valid:
        raise ValueError("Expected a valid course setup.")
    ticks = []
    for record in records:
        if (record.kind != "course_tick" or not record.valid or record.run_id != setup.run_id
                or record.revision != setup.revision or record.source != setup.source
                or record.sequence != len(ticks) + 1
                or (ticks and record.capture_seconds <= ticks[-1]["time"])):
            raise ValueError(f"Invalid or out-of-sequence course tick {record.sequence}.")
        ticks.append({**record.data, "time": record.capture_seconds})
    if not ticks:
        raise ValueError("Recording has no course ticks.")
    return setup, ticks


def summarize(setup, ticks):
    phases = []
    for tick in ticks:
        if not phases or phases[-1]["phase"] != tick["phase"]:
            phases.append({"phase": tick["phase"], "time": tick["time"]})
    return {
        "run_id": setup.run_id, "revision": setup.revision, **setup.data,
        "outcome": ticks[-1]["phase"], "message": ticks[-1]["message"],
        "duration_seconds": ticks[-1]["time"],
        "minimum_clearance_m": min(tick["clearance_m"] for tick in ticks),
        "final_pwm": ticks[-1]["target_pwm"], "phases": phases,
    }


def regression_suite(course, count, seed_start, hull):
    if count <= 0:
        raise ValueError("Count must be positive.")
    outcomes = Counter()
    failures = []
    cases = CASES[course]
    for index in range(count):
        seed = seed_start + index
        case = cases[index % len(cases)]
        setup, ticks = load_course(course_records(f"trial-{index}", "fixture", course, seed, case, hull))
        outcome = summarize(setup, ticks)
        expected = "complete" if case == "nominal" else "aborted"
        if outcome["outcome"] != expected or outcome["final_pwm"] != [0, 0]:
            failures.append(outcome)
        outcomes[f'{case}/{outcome["outcome"]}'] += 1
    return {"course": course, "trials": count, "outcomes": dict(outcomes), "failures": failures}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    record = commands.add_parser("record")
    record.add_argument("output", type=Path)
    record.add_argument("--run-id", required=True)
    record.add_argument("--revision", required=True)
    record.add_argument("--case", default="nominal")
    record.add_argument("--seed", type=int, default=0)
    suite = commands.add_parser("suite")
    suite.add_argument("--count", type=int, default=100)
    suite.add_argument("--seed-start", type=int, default=0)
    for sub in (record, suite):
        sub.add_argument("--course", choices=CASES, default="gate")
        sub.add_argument("--profile", type=Path)
    replay = commands.add_parser("replay")
    replay.add_argument("input", type=Path)
    report = commands.add_parser("report")
    report.add_argument("input", type=Path)
    report.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        if args.command in ("replay", "report"):
            with args.input.open(encoding="utf-8") as stream:
                setup, ticks = load_course(read_records(stream))
            result = summarize(setup, ticks)
            if args.command == "report":
                data = json.dumps({"summary": result, "ticks": ticks}, allow_nan=False).replace("<", "\\u003c")
                template = Path(__file__).with_name("replay.html").read_text(encoding="utf-8")
                with args.output.open("x", encoding="utf-8") as stream:
                    stream.write(template.replace("__REPLAY_DATA__", data, 1))
                return
        elif args.command == "suite":
            result = regression_suite(args.course, args.count, args.seed_start, load_hull(args.profile))
        else:
            hull = load_hull(args.profile)
            if args.case not in CASES[args.course]:
                raise ValueError(f"Unknown scenario for {args.course}: {args.case}")
            with args.output.open("x", encoding="utf-8") as stream:
                for item in course_records(args.run_id, args.revision, args.course, args.seed, args.case, hull):
                    write_record(stream, item)
            return
        print(json.dumps(result, indent=2))
        return int(bool(result.get("failures")))
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
