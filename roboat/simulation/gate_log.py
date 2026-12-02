"""Record a deterministic gate simulation or summarize an existing recording."""

import argparse
from itertools import groupby
import json
from pathlib import Path

from gate import GateSimulation
from roboat.core.drive_math import mix
from roboat.core.records import Record, read_records, write_record


def gate_records(run_id, revision):
    simulation = GateSimulation()
    applied = (0, 0)
    for tick in range(701):
        capture_seconds = tick / 20
        demand = simulation.update(capture_seconds, applied)
        target = mix(*demand, power=100)
        yield Record(run_id, "gate-sim", tick, capture_seconds, revision, "gate_tick", True,
                     {**simulation.status(), "previous_pwm": list(applied), "target_pwm": list(target)})
        if not simulation.navigator.active:
            return
        applied = target


def summarize(records):
    replay = (record for record in records if record.kind == "gate_tick" and record.valid)
    phases = []
    final = None
    for phase, group in groupby(replay, key=lambda record: record.data["phase"]):
        first = next(group)
        phases.append({"phase": phase, "capture_seconds": first.capture_seconds})
        final = first
        for record in group:
            final = record
    if final is None:
        raise ValueError("No valid gate ticks in the recording.")
    return {
        "run_id": final.run_id,
        "revision": final.revision,
        "phases": phases,
        "final": final.data,
        "duration_seconds": final.capture_seconds,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    record = subparsers.add_parser("record")
    record.add_argument("path", type=Path)
    record.add_argument("--run-id", required=True)
    record.add_argument("--revision", required=True)
    replay = subparsers.add_parser("replay")
    replay.add_argument("path", type=Path)
    args = parser.parse_args()
    try:
        if args.command == "record":
            with args.path.open("x", encoding="utf-8") as stream:
                for item in gate_records(args.run_id, args.revision):
                    write_record(stream, item)
        else:
            with args.path.open(encoding="utf-8") as stream:
                print(json.dumps(summarize(read_records(stream)), indent=2))
    except (OSError, KeyError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
