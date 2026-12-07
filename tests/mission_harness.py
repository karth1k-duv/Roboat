"""Deterministic mission test double: a kinematic hull, synthetic boat maps and ZED-style yaw.

This is not a simulator product. Gazebo is Roboat's simulator. These fakes keep the
mission behavior regressions fast and repeatable on machines without Gazebo.
"""

from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
import math
from math import atan2, cos, hypot, sin
from random import Random

from roboat.autonomy.allocation import allocate
from roboat.core.records import Record
from roboat.localization.local_state import world_offset
from roboat.missions.runner import Mission, thrust_record

STEP = 0.05


@dataclass(frozen=True)
class GatePose:
    """Boat center in the course frame; +x is to starboard of the start heading."""

    x: float
    y: float
    heading: float  # Radians clockwise from the start heading.


def yaw_error(angle):
    return atan2(sin(angle), cos(angle))


def advance_pose(pose, applied, dt, current=0.05):
    """Minimal kinematic hull: 0.9 m/s per unit mean thrust, 0.8 rad/s per unit thrust difference."""
    left, right = (pwm / 255 for pwm in applied)
    heading = yaw_error(pose.heading + 0.8 * (left - right) * dt)
    speed = 0.9 * (left + right)
    return GatePose(pose.x + (speed * sin(heading) + current) * dt, pose.y + speed * cos(heading) * dt, heading)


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


class SimPerception:
    def __init__(self, seed, markers, *, revision, fov_deg=130, range_m=10.5, noise_m=0.045,
                 dropout=0.11, false_positive=0.07, frame_dropout=0.05):
        self.rng = Random(seed)
        self.markers = markers
        self.revision = revision
        self.fov_deg, self.range_m, self.noise_m = fov_deg, range_m, noise_m
        self.dropout, self.false_positive, self.frame_dropout = dropout, false_positive, frame_dropout
        self.sequence = 0

    def capture(self, pose, now, run_id):
        self.sequence += 1
        if self.rng.random() < self.frame_dropout:
            return None
        objects = []
        for marker in self.markers:
            observation = marker.relative_to(pose)
            x, y = observation["starboard_m"], observation["ahead_m"]
            bearing = math.degrees(math.atan2(x, y))
            # Forward camera and a narrower aft view. Both use the same map format.
            if (min(abs(bearing), 180 - abs(bearing) + 20) <= self.fov_deg / 2
                    and math.hypot(x, y) <= self.range_m and self.rng.random() >= self.dropout):
                x += self.rng.gauss(0, self.noise_m)
                y += self.rng.gauss(0, self.noise_m)
                objects.append({**observation, "color": marker.label, "range_source": "simulated",
                                "starboard_m": x, "ahead_m": y, "range_m": math.hypot(x, y),
                                "bearing_deg": math.degrees(math.atan2(x, y)), "cameras": ["course-camera"]})
        if self.rng.random() < self.false_positive:
            color = self.rng.choice(("red", "green", "blue"))
            objects.append({"kind": "buoy", "label": color, "color": color, "range_source": "simulated",
                            "starboard_m": self.rng.uniform(-4, 4), "ahead_m": self.rng.uniform(2, 10)})
        return Record(run_id, "course-camera", self.sequence, now, self.revision, "boat_map", True,
                      {"objects": objects})


def practice_markers(pose=GatePose(0, 0, 0), *, gate=True, slalom=True, radius=0.18):
    coordinates = []
    if gate:
        coordinates += [(-2, 9, "green"), (2, 9, "red")]
    if slalom:
        start = 24 if gate else 7
        coordinates += [(0, start + 8 * i, "blue") for i in range(4)]
    return tuple(Marker(pose.x + dx, pose.y + dy, color, radius)
                 for x, y, color in coordinates
                 for dx, dy in [world_offset(x, y, math.degrees(pose.heading))])


def yaw_record(run_id, revision, sequence, now, rate):
    return Record(run_id, "virtual-zed", sequence, now, revision, "zed_yaw", True, {"yaw_rate_dps": rate})


def trial(course, seed, scenario="full", *, emit=None, revision="working-tree", tuning=None):
    if scenario != "full":
        raw = {**course.raw, "tasks": [{k: v for k, v in task.items() if k != "transition"}
                                        for task in course.tasks if task["task"] == scenario]}
        course = replace(course, raw=raw)
    if not course.tasks:
        raise ValueError("The configuration does not contain the scenario task.")
    rng = Random(seed)
    run_id = f"phase3-4-{scenario}-{seed}"
    start = GatePose(rng.uniform(-0.65, 0.65), rng.uniform(-0.3, 0.3), math.radians(rng.uniform(-4, 4)))
    pose = start
    markers = practice_markers(gate=scenario != "slalom", slalom=scenario != "gate",
                               radius=course.raw["buoy_radius_m"])
    blues = [marker for marker in markers if marker.label == "blue"]
    slalom = next((task for task in course.tasks if task["task"] == "slalom"), None)
    camera = SimPerception(seed, markers, revision=revision)
    mission = Mission(course, run_id, revision, 0, simulated=True, emit=emit, tuning=tuning)
    applied = (0, 0)
    minimum = math.inf
    contacts = set()
    verified = set()
    bad_crossings = set()
    contact_ticks = 0
    at_dock = False
    current = rng.uniform(-0.026, 0.026)
    sequence = 0
    for tick in range(9001):
        now = tick * STEP
        if tick:
            previous = pose
            # The minimal kinematic hull above.
            pose = advance_pose(pose, applied, STEP, current)
            rate = math.degrees(yaw_error(pose.heading - previous.heading)) / STEP
            for sample in range(1, 21):  # Full-rate 400 Hz gyro through the shared estimator.
                sequence += 1
                record = yaw_record(run_id, revision, sequence, now - STEP + sample * STEP / 20,
                                    rate + rng.gauss(0.0, 0.035))
                mission.ingest(record, now + 1e-9)
        else:
            mission.ingest(yaw_record(run_id, revision, sequence, now, 0.0), now)
        if tick % 2 == 0:
            if record := camera.capture(pose, now, run_id):
                mission.ingest(record, now)
        for index, marker in enumerate(markers):
            clearance = marker.clearance(pose, course.length, course.beam)
            minimum = min(minimum, clearance)
            if clearance <= 0:
                contact_ticks += 1
                if index not in contacts:
                    mission.contact(now, f"{marker.label}-{index}")
                    contacts.add(index)

        # Ground truth checks are independent of the estimator and completion logic.
        depths = course.length / 2 * abs(math.cos(pose.heading)) + course.beam / 2 * abs(math.sin(pose.heading))
        breadth = course.length / 2 * abs(math.sin(pose.heading)) + course.beam / 2 * abs(math.cos(pose.heading))
        if scenario != "slalom" and mission.task_name == "gate":
            gate_y = markers[0].y
            if tick and previous.y < gate_y <= pose.y:
                if markers[0].x + markers[0].radius + breadth < pose.x < markers[1].x - markers[1].radius - breadth:
                    verified.add("gate_crossing")
                else:
                    bad_crossings.add("gate")
            if "gate_crossing" in verified and pose.y - depths > gate_y + markers[0].radius:
                verified.add("gate")
        if slalom and mission.task_name == "slalom":
            for index, (marker, side) in enumerate(zip(blues, slalom["sides"])):
                if tick and previous.y < marker.y <= pose.y:
                    sign = 1 if side == "starboard" else -1
                    if (pose.x - marker.x) * sign > breadth + marker.radius:
                        verified.add(f"cross-{index}")
                    else:
                        bad_crossings.add(f"slalom-{index}")
                if f"cross-{index}" in verified and pose.y - depths > marker.y + marker.radius:
                    verified.add(f"slalom-{index}")
        if tick % 2 == 0:
            command = mission.step(now)
            applied = allocate((command.left + command.right) / 2, (command.left - command.right) / 2, 100,
                               motors="minn_kota").minn_kota
            mission.record_command(now, command, {"virtual_pwm": applied})
            mission.ingest(thrust_record(run_id, revision, tick, now, applied, source="virtual-mixer"), now)
        if not mission.active:
            at_dock = math.hypot(pose.x - start.x, pose.y - start.y) <= 1.25
            break
    if mission.active:
        mission.stop(now, "Simulation time limit reached.", status="aborted")
    expected = {"gate"} if scenario != "slalom" else set()
    if slalom:
        expected |= {f"slalom-{i}" for i in range(len(slalom["sides"]))}
    missing = expected - verified
    result = {"run_id": run_id, "seed": seed, "status": mission.status, "reason": mission.reason,
              "contacts": len(contacts), "contact_ticks": contact_ticks, "minimum_clearance_m": round(minimum, 3),
              "hull_clear": not (missing or bad_crossings or contacts), "missing_passages": sorted(missing),
              "wrong_crossings": sorted(bad_crossings), "returned_to_dock": at_dock if scenario == "full" else None,
              "duration_s": round(now, 2), "final_pwm": list(applied)}
    result["passed"] = (mission.status == "complete" and result["hull_clear"] and applied == (0, 0)
                        and (scenario != "full" or at_dock))
    return result


def _quiet_trial(arguments):
    course, seed, scenario, revision = arguments
    return trial(course, seed, scenario, emit=lambda _: None, revision=revision)


def suite(course, scenario, count, seed, revision, *, workers=1):
    """Run seeds seed..seed+count-1. Seeds are independent, so workers > 1 gives the same results."""
    outcomes = Counter()
    failures = []
    worst = math.inf
    contacts = 0
    jobs = [(course, i, scenario, revision) for i in range(seed, seed + count)]
    if workers > 1:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            results = list(pool.map(_quiet_trial, jobs, chunksize=max(1, count // (4 * workers))))
    else:
        results = map(_quiet_trial, jobs)
    for result in results:
        outcomes["passed" if result["passed"] else "failed"] += 1
        contacts += result["contacts"]
        worst = min(worst, result["minimum_clearance_m"])
        if not result["passed"]:
            failures.append(result)
    return {"scenario": scenario, "seed_start": seed, "trials": count, "outcomes": dict(outcomes),
            "contacts": contacts, "minimum_clearance_m": worst, "failures": failures}
