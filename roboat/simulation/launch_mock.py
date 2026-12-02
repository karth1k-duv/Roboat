"""Produce disconnected Launch inspection and judge-result fixtures."""

import argparse
from dataclasses import replace
import json
from pathlib import Path

from roboat.competition.scoring import score_records
from roboat.core.records import Record, read_records, write_record


SCENARIOS = ("reviewed", "stop", "lost_link", "inspection_pending")
OUTCOMES = ("object_deployed", "target_reached", "landing_zone", "retained_on_target")


def mock_records(run_id, revision, scenario):
    attempt = "launch-01"
    if scenario not in SCENARIOS:
        raise ValueError(f"Unknown scenario: {scenario}")
    inspection = scenario != "inspection_pending"
    yield Record(run_id, "launch-mock", 0, 0, revision, "launch_inspection_fixture", True, {
        "attempt": attempt, "simulated_pass": inspection, "hardware_connected": False,
    })
    if scenario != "reviewed":
        yield Record(run_id, "launch-mock", 1, 1, revision, "launch_session_fixture", True, {
            "attempt": attempt, "state": "aborted" if inspection else "blocked",
            "reason": scenario, "hardware_connected": False,
        })
        return
    for sequence, event in enumerate(OUTCOMES, start=1):
        yield Record(run_id, "launch-mock", sequence, float(sequence), revision, "launch_judge_fixture", True, {
            "attempt": attempt, "event_id": f"{attempt}:{event}", "event": event, "task": 6,
            "confirmed": True, "evidence": "synthetic-observer-clip", "zone": "center" if event == "landing_zone" else None,
        })


def practice_score(records, rules, run_id):
    fixtures = (replace(record, kind="judge_event") for record in records
                if record.kind == "launch_judge_fixture" and record.source == "launch-mock")
    return {"practice_fixture": True, **score_records(fixtures, rules, run_id)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    record = commands.add_parser("record")
    record.add_argument("output", type=Path)
    record.add_argument("--run-id", required=True)
    record.add_argument("--revision", required=True)
    record.add_argument("--scenario", choices=SCENARIOS, default="reviewed")
    score = commands.add_parser("score")
    score.add_argument("input", type=Path)
    score.add_argument("rules", type=Path)
    score.add_argument("--run-id", required=True)
    args = parser.parse_args()
    try:
        if args.command == "record":
            with args.output.open("x", encoding="utf-8") as stream:
                for item in mock_records(args.run_id, args.revision, args.scenario):
                    write_record(stream, item)
        else:
            rules = json.loads(args.rules.read_text(encoding="utf-8"))
            with args.input.open(encoding="utf-8") as stream:
                print(json.dumps(practice_score(read_records(stream), rules, args.run_id), indent=2))
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
