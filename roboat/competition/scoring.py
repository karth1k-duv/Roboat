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
    mission = None
    for record in records:
        if record.run_id != run_id or not record.valid:
            continue
        if record.kind == "mission_event" and record.data.get("event") == "mission_start":
            mission = {"gps_free": record.data.get("gps_free") is True,
                       "simulated": record.data.get("simulated") is True, "outcome": None,
                       "tasks": [], "contacts": 0, "operator_interventions": 0, "command_sources": set()}
        if mission is not None:
            event = record.data.get("event")
            if record.kind == "mission_task" and event in ("task_start", "task_end"):
                mission["tasks"].append({"capture_seconds": record.capture_seconds, **record.data})
            elif record.kind == "mission_event":
                if event == "mission_end":
                    mission["outcome"] = record.data.get("outcome")
                elif event == "contact":
                    mission["contacts"] += 1
                elif event == "operator_intervention":
                    mission["operator_interventions"] += 1
            elif record.kind == "mission_command":
                for ref in record.data.get("inputs", []):
                    if isinstance(ref, dict) and isinstance(ref.get("source"), str):
                        mission["command_sources"].add(ref["source"])
        if record.kind != "judge_event":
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
    result = {"ruleset": rules["ruleset"], "run_id": run_id, "points": points, "subtotal": sum(points.values())}
    if mission is not None:
        mission["command_sources"] = sorted(mission["command_sources"])
        result["mission_evidence"] = mission
    return result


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
