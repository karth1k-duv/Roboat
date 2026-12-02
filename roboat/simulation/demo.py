"""Generate an end-to-end offline rehearsal archive for the boat and dock."""

import argparse
import json
from pathlib import Path

from roboat.core.records import Record, write_record
from roboat.core.run_manifest import host_directory, initialize, seal, verify
from roboat.simulation.course import PRACTICE_HULL, STEP, course_records, load_course, load_hull, summarize
from roboat.simulation.esp32 import sample
from roboat.simulation.launch_mock import mock_records, practice_score
from roboat.telemetry.dock import SampleLog


def write_log(path, records):
    with path.open("x", encoding="utf-8") as stream:
        for record in records:
            write_record(stream, record)


def rehearse(root, run_id, revision, seed, hull=PRACTICE_HULL, *, gate_case="nominal"):
    if host_directory(root, run_id, "boat").parent.exists():
        raise ValueError("Choose a new run ID for the rehearsal.")
    metadata = {"seed": seed, "hull_profile": hull[0], "hardware_connected": False}
    ruleset = "aimm-icc-2025-practice-bonuses"
    boat = initialize(root, run_id, "boat", revision, "simulation", ruleset, metadata)
    dock = initialize(root, run_id, "dock", revision, "simulation", ruleset, metadata)
    timeline = []
    elapsed = 0

    def transition(task, state, evidence):
        timeline.append(Record(run_id, "mission-fixture", len(timeline), elapsed, revision,
                               "mission_event", True, {
                                   "task": task, "state": state, "evidence": evidence,
                                   "verification": "simulation",
                               }))

    ready = True
    for task, course, case in ((1, "gate", gate_case), (2, "slalom", "nominal")):
        name = f"{course}.jsonl"
        transition(task, "started", f"boat/{name}")
        records = list(course_records(run_id, revision, course, seed, case, hull))
        result = summarize(*load_course(records))
        write_log(boat / name, records)
        elapsed += result["duration_seconds"]
        transition(task, result["outcome"], f"boat/{name}")
        elapsed += STEP
        if result["outcome"] != "complete":
            ready = False
            break

    launch = []
    if ready:
        launch = list(mock_records(run_id, revision, "reviewed"))
        write_log(dock / "launch.jsonl", launch)
        receiver = SampleLog(dock / "illuminance.jsonl", run_id, revision)
        for sequence in range(20):
            packet = sample(sequence)
            if sequence == 11:
                packet.update(lux=None, valid=False)
            receiver.accept(packet, sequence)
        (dock / "illuminance.csv").write_bytes(receiver.csv_text().encode("utf-8"))

        evidence = {
            3: ("awaiting_judge_evidence", None),
            4: ("awaiting_dataset", None),
            5: ("sensor_fixture_ready", "dock/illuminance.jsonl"),
            6: ("disconnected_fixture_complete", "dock/launch.jsonl"),
            7: ("awaiting_dataset", None),
            8: ("receiver_fixture_complete", "dock/illuminance.csv"),
            9: ("awaiting_field_evidence", None),
        }
        for task, (state, path) in evidence.items():
            transition(task, state, path)
    else:
        transition(None, "stopped_before_next_task", None)

    write_log(boat / "mission.jsonl", timeline)
    report = {"run_id": run_id, "run_type": "simulation", "navigation_complete": ready,
              "timeline": [record.data for record in timeline], "confirmed_points": None}
    if launch:
        path = Path(__file__).resolve().parents[2] / "config/launch-2025-practice.json"
        rules = json.loads(path.read_text(encoding="utf-8"))
        report["launch_fixture_score"] = practice_score(launch, rules, run_id)
    (dock / "rehearsal.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    for folder in (boat, dock):
        seal(folder)
        verify(folder)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("run_id")
    parser.add_argument("--revision", required=True)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--profile", type=Path)
    parser.add_argument("--gate-case", choices=("nominal", "missing_buoys", "narrow_gate", "invalid_range"),
                        default="nominal")
    args = parser.parse_args()
    try:
        report = rehearse(args.root, args.run_id, args.revision, args.seed, load_hull(args.profile),
                          gate_case=args.gate_case)
        print(json.dumps(report, indent=2))
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
