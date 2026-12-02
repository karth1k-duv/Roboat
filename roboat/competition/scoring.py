"""Calculate a practice subtotal from a reviewed event log and rules file."""

import argparse
import json
from pathlib import Path

from roboat.core.records import read_records


def score_records(records, rules, run_id):
    if not isinstance(rules.get("ruleset"), str) or not rules["ruleset"]:
        raise ValueError("A ruleset ID is required.")
    for name, rule in rules["events"].items():
        tasks = rule.get("tasks")
        if (
            type(rule.get("points")) is not int
            or type(rule.get("once_per_task", False)) is not bool
            or (tasks is not None and (
                not isinstance(tasks, list)
                or any(task is not None and (type(task) is not int or not 1 <= task <= 9)
                       for task in tasks)
            ))
        ):
            raise ValueError(f"Invalid scoring rule for {name}.")

    seen = {}
    credited_tasks = set()
    points = {}
    for record in records:
        if record.run_id != run_id or record.kind != "judge_event" or not record.valid:
            continue
        if record.data.get("confirmed") is not True:
            continue
        event_id, event, task = (record.data.get(key) for key in ("event_id", "event", "task"))
        if not isinstance(event, str) or not isinstance(event_id, str) or not event_id.strip():
            raise ValueError("Confirmed judge event requires a name and event ID.")
        if task is not None and (type(task) is not int or not 1 <= task <= 9):
            raise ValueError(f"Invalid task for event {event_id}.")
        identity = (event, task)
        if event_id in seen and seen[event_id] != identity:
            raise ValueError(f"Conflicting entries for event {event_id}.")
        if event_id in seen:
            continue
        seen[event_id] = identity
        rule = rules["events"].get(event)
        if rule is None:
            continue
        if rule.get("tasks") is not None and task not in rule["tasks"]:
            continue
        if rule.get("once_per_task") and identity in credited_tasks:
            continue
        credited_tasks.add(identity)
        points[event] = points.get(event, 0) + rule["points"]
    return {"ruleset": rules["ruleset"], "run_id": run_id,
            "points": points, "subtotal": sum(points.values())}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("rules", type=Path)
    parser.add_argument("records", type=Path)
    parser.add_argument("run_id")
    args = parser.parse_args()
    try:
        rules = json.loads(args.rules.read_text(encoding="utf-8"))
        with args.records.open(encoding="utf-8") as stream:
            result = score_records(read_records(stream), rules, args.run_id)
    except (OSError, AttributeError, KeyError, TypeError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
