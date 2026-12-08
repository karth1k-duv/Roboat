"""Deterministic mission test double: a hull with Gazebo's lags, synthetic boat maps and ZED-style yaw.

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
from roboat.localization.gyro_calibration import GyroCalibrator
from roboat.localization.local_state import world_offset
from roboat.missions.runner import Mission, thrust_record
from sim.gazebo.course import load_vehicle

STEP = 0.05
_VEHICLE = load_vehicle()
# The Gazebo hull's speed and turn lags, so seeded runs see the same inertia as Gazebo runs.
GAZEBO_LAGS_S = (_VEHICLE.surge_time_constant_s, _VEHICLE.yaw_time_constant_s)
# ZED 2i datasheet gyro noise, read as the per-sample deviation at the 400 Hz rate, and the
# largest constant gyro bias a run draws. The estimator has to learn the bias from buoys.
GYRO_NOISE_DPS = 0.16
GYRO_BIAS_MAX_DPS = 0.1
# Stereo range 1-sigma per square meter of range, measured from Gazebo's ZED buoy maps against truth
# on 2026-12-07 (0.24 m at 9-12 m, 0.98 m at 15-18 m).
STEREO_DEPTH_NOISE_PER_M2 = 0.004
# Focal length times baseline (about 6 px of disparity at 10 m). A range error is a disparity error,
# and part of it follows the buoy's disparity, so it persists while the range changes slowly and
# averaging frames does not remove it. In Gazebo (seed 1, 2026-12-07) errors at 8-12 m kept a
# correlation of 0.45 for 0.1 s and 0.34 for 2 s: a share of 0.65 of the deviation.
STEREO_FOCAL_BASELINE_PX_M = 60.0
STEREO_CORRELATED_SHARE = 0.65
# Gazebo's cameras range buoys out to about 30 m.
CAMERA_RANGE_M = 30.0
# The hull waits this long at neutral before the start while Pilot reads the gyro for its bias.
# It yaws with the waves (0.2-0.8 deg/s, 3-6 s periods) and drifts up to half a degree overall.
PRESTART_S = 60.0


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


class LaggedHull:
    """The kinematic hull's thrust and turn scales with mass and drag, like the Gazebo hull.

    Thrust pushes along the heading and drag acts on the whole velocity, so after a turn the hull
    keeps sliding in its old direction while it reaches the new one. Speed and turn rate settle
    with first-order lags (Gazebo hull: about 0.92 s and 1.3 s, from config/course-gazebo-vehicle.json).
    """

    def __init__(self, speed_lag_s, turn_lag_s):
        self.speed_lag_s, self.turn_lag_s = speed_lag_s, turn_lag_s
        self.vx = self.vy = self.rate = 0.0

    def advance(self, pose, applied, dt, current=0.05):
        left, right = (pwm / 255 for pwm in applied)
        self.rate += (0.8 * (left - right) - self.rate) * min(1.0, dt / self.turn_lag_s)
        heading = yaw_error(pose.heading + self.rate * dt)
        thrust_speed, blend = 0.9 * (left + right), min(1.0, dt / self.speed_lag_s)
        self.vx += (thrust_speed * sin(heading) - self.vx) * blend
        self.vy += (thrust_speed * cos(heading) - self.vy) * blend
        return GatePose(pose.x + (self.vx + current) * dt, pose.y + self.vy * dt, heading)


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
    def __init__(self, seed, markers, *, revision, fov_deg=130, range_m=CAMERA_RANGE_M, noise_m=0.045,
                 depth_noise_per_m2=STEREO_DEPTH_NOISE_PER_M2, dropout=0.11, false_positive=0.07, frame_dropout=0.05):
        self.rng = Random(seed)
        self.markers = markers
        self.phases = [self.rng.uniform(0, 2 * math.pi) for _ in markers]
        self.revision = revision
        self.fov_deg, self.range_m, self.noise_m = fov_deg, range_m, noise_m
        self.depth_noise_per_m2 = depth_noise_per_m2
        self.dropout, self.false_positive, self.frame_dropout = dropout, false_positive, frame_dropout
        self.sequence = 0

    def capture(self, pose, now, run_id):
        self.sequence += 1
        if self.rng.random() < self.frame_dropout:
            return None
        objects = []
        for marker, phase in zip(self.markers, self.phases):
            observation = marker.relative_to(pose)
            x, y = observation["starboard_m"], observation["ahead_m"]
            bearing = math.degrees(math.atan2(x, y))
            # Forward camera and a narrower aft view. Both use the same map format.
            if (min(abs(bearing), 180 - abs(bearing) + 20) <= self.fov_deg / 2
                    and math.hypot(x, y) <= self.range_m and self.rng.random() >= self.dropout):
                # Stereo depth error is disparity error, so it grows with the square of range and acts
                # along the line of sight. Most of it is set by the disparity itself.
                distance = math.hypot(x, y)
                disparity = STEREO_FOCAL_BASELINE_PX_M / distance
                correlated = math.sqrt(2) * math.sin(2 * math.pi * disparity + phase)
                white = self.rng.gauss(0, 1)
                error = self.depth_noise_per_m2 * STEREO_FOCAL_BASELINE_PX_M * (
                    STEREO_CORRELATED_SHARE * correlated + math.sqrt(1 - STEREO_CORRELATED_SHARE ** 2) * white)
                if disparity + error <= 0.5:
                    continue
                stretch = disparity / (disparity + error)
                x = x * stretch + self.rng.gauss(0, self.noise_m)
                y = y * stretch + self.rng.gauss(0, self.noise_m)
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


def prestart_gyro(seed, run_id, revision, bias_dps, seconds):
    """A GyroCalibrator fed with the quiet wait before the start, which ends at time seconds."""
    rng = Random(seed + 104729)
    amplitude, period, phase = rng.uniform(0.2, 0.8), rng.uniform(3, 6), rng.uniform(0, 2 * math.pi)
    drift = rng.uniform(-0.5, 0.5) / seconds
    calibrator = GyroCalibrator()
    for sequence in range(1, int(seconds * 400)):
        now = sequence / 400
        wave = amplitude * math.sin(2 * math.pi * now / period + phase)
        calibrator.add(yaw_record(run_id, revision, sequence, now,
                                  wave + drift + bias_dps + rng.gauss(0.0, GYRO_NOISE_DPS)))
    return calibrator


def trial(course, seed, scenario="full", *, emit=None, revision="working-tree", tuning=None,
          lags_s=GAZEBO_LAGS_S, trace=False, prestart_s=PRESTART_S):
    """One seeded run. lags_s=None uses the kinematic hull, which reaches a new speed at once.

    trace=True adds the estimate and the truth in the dock frame every tick, for estimator studies.
    prestart_s=0 starts without a gyro bias calibration.
    """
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
    gyro_bias = Random(seed + 7919).uniform(-GYRO_BIAS_MAX_DPS, GYRO_BIAS_MAX_DPS)
    started = prestart_s
    calibrator = prestart_gyro(seed, run_id, revision, gyro_bias, started) if started else None
    mission = Mission(course, run_id, revision, started, simulated=True, emit=emit, tuning=tuning,
                      gyro_calibrator=calibrator)
    applied = (0, 0)
    minimum = math.inf
    contacts = set()
    verified = set()
    bad_crossings = set()
    contact_ticks = 0
    at_dock = False
    current = rng.uniform(-0.026, 0.026)
    hull = LaggedHull(*lags_s) if lags_s else None
    errors, heading_errors, rows = [], [], []
    sequence = int(started * 400)
    for tick in range(9001):
        now = started + tick * STEP
        if tick:
            previous = pose
            # The minimal kinematic hull above, or with mass and drag when lags_s is set.
            pose = hull.advance(pose, applied, STEP, current) if hull else advance_pose(pose, applied, STEP, current)
            rate = math.degrees(yaw_error(pose.heading - previous.heading)) / STEP
            for sample in range(1, 21):  # Full-rate 400 Hz gyro through the shared estimator.
                sequence += 1
                record = yaw_record(run_id, revision, sequence, now - STEP + sample * STEP / 20,
                                    rate + gyro_bias + rng.gauss(0.0, GYRO_NOISE_DPS))
                mission.ingest(record, now + 1e-9)
        else:
            mission.ingest(yaw_record(run_id, revision, sequence, now, 0.0), now)
        if tick % 2 == 0:
            if record := camera.capture(pose, now, run_id):
                mission.ingest(record, now)
        if tick and mission.active:
            # Estimate against truth, both in the dock frame (origin and axes at the start pose).
            estimate, dx, dy = mission.state.pose, pose.x - start.x, pose.y - start.y
            c, s = math.cos(start.heading), math.sin(start.heading)
            true_x, true_y = dx * c - dy * s, dx * s + dy * c
            true_heading = math.degrees(yaw_error(pose.heading - start.heading))
            errors.append(hypot(estimate.x - true_x, estimate.y - true_y))
            heading_errors.append(abs(math.degrees(yaw_error(math.radians(estimate.heading_deg - true_heading)))))
            if trace:
                rows.append((round(now - started, 2), mission.task_name, mission.phase, round(estimate.x, 3), round(estimate.y, 3),
                             round(estimate.heading_deg, 2), round(true_x, 3), round(true_y, 3),
                             round(true_heading % 360, 2), dict(mission.state.stats)))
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
              "duration_s": round(now - started, 2), "final_pwm": list(applied),
              "max_position_error_m": round(max(errors, default=0.0), 3),
              "rms_position_error_m": round(math.sqrt(sum(e * e for e in errors) / max(1, len(errors))), 3),
              "max_heading_error_deg": round(max(heading_errors, default=0.0), 2)}
    if trace:
        result["trace"] = rows
    result["passed"] = (mission.status == "complete" and result["hull_clear"] and applied == (0, 0)
                        and (scenario != "full" or at_dock))
    return result


def _quiet_trial(arguments):
    course, seed, scenario, revision, lags_s = arguments
    return trial(course, seed, scenario, emit=lambda _: None, revision=revision, lags_s=lags_s)


def suite(course, scenario, count, seed, revision, *, workers=1, lags_s=GAZEBO_LAGS_S):
    """Run seeds seed..seed+count-1. Seeds are independent, so workers > 1 gives the same results."""
    outcomes = Counter()
    failures = []
    worst = math.inf
    contacts = 0
    position_error = heading_error = 0.0
    durations, rms_errors = [], []
    jobs = [(course, i, scenario, revision, lags_s) for i in range(seed, seed + count)]
    if workers > 1:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            results = list(pool.map(_quiet_trial, jobs, chunksize=max(1, count // (4 * workers))))
    else:
        results = map(_quiet_trial, jobs)
    for result in results:
        outcomes["passed" if result["passed"] else "failed"] += 1
        contacts += result["contacts"]
        worst = min(worst, result["minimum_clearance_m"])
        position_error = max(position_error, result["max_position_error_m"])
        heading_error = max(heading_error, result["max_heading_error_deg"])
        rms_errors.append(result["rms_position_error_m"])
        if result["passed"]:
            durations.append(result["duration_s"])
        if not result["passed"]:
            failures.append(result)
    return {"scenario": scenario, "seed_start": seed, "trials": count, "outcomes": dict(outcomes),
            "contacts": contacts, "minimum_clearance_m": worst, "failures": failures,
            "max_position_error_m": position_error, "max_heading_error_deg": heading_error,
            "mean_rms_position_error_m": round(sum(rms_errors) / len(rms_errors), 3) if rms_errors else None,
            "mean_passed_duration_s": round(sum(durations) / len(durations), 1) if durations else None}
