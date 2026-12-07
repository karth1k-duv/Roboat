"""Headless acceptance harness. The mission driver is supplied by the autonomy owner."""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from importlib import import_module
import json
import math
import os
from pathlib import Path
import tempfile
import time
from typing import Protocol

from roboat.core.records import read_records
from roboat.simulation.gazebo_bridge import DrivePwm, drive_publisher, publish_drive, read_link, ros_context
from sim.gazebo.course import Course, Vehicle, layout, load_course


@dataclass(frozen=True)
class RunInputs:
    output_dir: Path
    course_path: Path
    seed: int


@dataclass(frozen=True)
class MissionTick:
    drive: DrivePwm = DrivePwm()
    outcome: str = "running"  # running, passed, failed
    detail: str = ""

    def __post_init__(self):
        if self.outcome not in ("running", "passed", "failed") or not isinstance(self.drive, DrivePwm):
            raise ValueError("Mission tick needs DrivePwm and a supported outcome")


class MissionDriver(Protocol):
    def tick(self) -> MissionTick:
        """Use simulated sensor/perception files in RunInputs and return promptly."""

    def close(self) -> None:
        """Release run-owned resources."""


@dataclass(frozen=True)
class Result:
    seed: int
    passed: bool
    reason: str
    contact_pairs: tuple[tuple[str, str], ...]
    minimum_clearance_m: float | None
    sim_seconds: float | None
    wall_seconds: float
    pose_samples: int


def hull_clearance(course: Course, vehicle: Vehicle, east, north, yaw):
    """Minimum separation between the oriented horizontal hull and the buoy cylinders."""
    c, s = math.cos(yaw), math.sin(yaw)
    distances = []
    for buoy in course.buoys:
        dx, dy = buoy.east_m - east, buoy.north_m - north
        ahead, port = c * dx + s * dy, -s * dx + c * dy
        x = abs(ahead) - vehicle.length_m / 2
        y = abs(port) - vehicle.beam_m / 2
        rect_distance = math.hypot(max(0, x), max(0, y)) + min(0, max(x, y))
        distances.append(rect_distance - course.buoy_radius_m)
    return min(distances)


class Evidence:
    def __init__(self, course, vehicle):
        self.course, self.vehicle = course, vehicle
        self.first = self.last = None
        self.clearance = None
        self.count = 0
        self.gap = False

    def observe(self, stamp, x, y, yaw):
        if self.last is not None and stamp <= self.last:
            return
        if self.first is None:
            self.first = stamp
        elif (stamp - self.last) / 1e9 > self.course.max_pose_gap_s:
            self.gap = True
        self.last = stamp
        self.count += 1
        clearance = hull_clearance(self.course, self.vehicle, x, y, yaw)
        self.clearance = clearance if self.clearance is None else min(self.clearance, clearance)

    def result(self, seed, mission, contacts, wall_seconds):
        detail = mission.detail or ("Mission reported completion" if mission.outcome == "passed" else "Mission did not complete")
        errors = []
        if self.count < 2 or self.gap:
            errors.append("incomplete pose evidence")
        if contacts:
            errors.append("collision contacts")
        if self.clearance is not None and self.clearance < self.course.minimum_clearance_m:
            errors.append("clearance below the configured minimum")
        reason = ", ".join((detail, *errors))
        return Result(seed, mission.outcome == "passed" and not errors, reason, tuple(contacts),
                      self.clearance, (self.last - self.first) / 1e9 if self.count >= 2 else None,
                      wall_seconds, self.count)


def latest(path):
    try:
        with path.open(encoding="utf-8") as stream:
            return next(read_records(stream), None)
    except FileNotFoundError:
        return None


def factory_for(text):
    module, colon, name = text.partition(":")
    if not module or not colon or not name:
        raise ValueError("--driver needs MODULE:FACTORY")
    factory = getattr(import_module(module), name, None)
    if not callable(factory):
        raise ValueError("--driver factory must be callable")
    return factory


def exercise(args, vehicle, course, factory):
    from roboat.simulation.gazebo import check_children, launch

    env = os.environ.copy()
    evidence = Evidence(course, vehicle)
    started = time.monotonic()
    mission = MissionTick(outcome="failed", detail="Simulator startup timed out")
    driver = None
    contacts = ()
    with launch(args, course, vehicle, env) as children:
        rclpy, context = ros_context()
        node = rclpy.create_node("roboat_gazebo_acceptance", context=context)
        publisher = drive_publisher(node)
        try:
            while time.monotonic() - started < course.startup_timeout_s:
                check_children(children)
                link = read_link(args.output_dir)
                if link.online:
                    publish_drive(publisher, DrivePwm(), link)
                    if not link.needs_neutral and publisher.get_subscription_count() == 1:
                        break
                time.sleep(1 / vehicle.watchdog_hz)
            else:
                return evidence.result(args.seed, mission, contacts, time.monotonic() - started)
            driver = factory(RunInputs(args.output_dir, args.course, args.seed))
            session = link.session
            active = time.monotonic()
            while True:
                check_children(children)
                link = read_link(args.output_dir)
                if not link.online or link.session != session or link.needs_neutral:
                    mission = MissionTick(outcome="failed", detail="Simulator link or command lease lost")
                    break
                row = latest(args.output_dir / "pose.jsonl")
                if row is not None and row.valid:
                    x, y, _ = row.data["position_m"]
                    evidence.observe(row.data["sim_stamp_ns"], x, y, row.data["yaw_rad"])
                if (time.monotonic() - active >= course.run_timeout_s
                        or (evidence.count >= 2 and (evidence.last - evidence.first) / 1e9 >= course.run_timeout_s)):
                    mission = MissionTick(outcome="failed", detail="Mission timed out")
                    break
                mission = driver.tick()
                if mission.outcome != "running":
                    break
                publish_drive(publisher, mission.drive, link)
                time.sleep(1 / vehicle.watchdog_hz)
        finally:
            try:
                publish_drive(publisher, DrivePwm(), read_link(args.output_dir))
                if driver is not None:
                    driver.close()
                row = latest(args.output_dir / "contacts.jsonl")
                if row is not None:
                    contacts = tuple(tuple(pair) for pair in row.data["collision_pairs"])
            finally:
                node.destroy_node()
                context.try_shutdown()
    return evidence.result(args.seed, mission, contacts, time.monotonic() - active)


def run_acceptance(args, vehicle):
    first = 0 if args.seed is None else args.seed
    if not 1 <= args.runs <= 10_000 or not 0 <= first <= first + args.runs - 1 < 2**31 - 1:
        raise ValueError("Provide 1 to 10000 runs with nonnegative 31-bit seeds below 2147483647")
    factory = factory_for(args.driver)
    course = load_course(args.course)
    root = args.output_dir
    root.mkdir(parents=True, exist_ok=True)
    batch = tempfile.mkdtemp(prefix="accept-", dir=root)
    passed = True
    for seed in range(first, first + args.runs):
        options = argparse.Namespace(**vars(args))
        options.output_dir = Path(batch) / f"seed-{seed}"
        options.seed = seed
        options.headless = True
        options.gazebo_host = "local"
        options.host_only = options.oak_jpeg = options.preview_jpeg = False
        try:
            result = exercise(options, vehicle, layout(course, seed), factory)
        except (OSError, ValueError, RuntimeError) as exc:
            result = Result(seed, False, str(exc), (), None, None, 0, 0)
        options.output_dir.mkdir(parents=True, exist_ok=True)
        payload = json.dumps(asdict(result), allow_nan=False)
        (options.output_dir / "result.json").write_text(payload + "\n", encoding="utf-8")
        print(payload, flush=True)
        passed = passed and result.passed
    return 0 if passed else 1
