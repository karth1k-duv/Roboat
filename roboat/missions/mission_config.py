"""Validated, versioned practice course, hull, thrust model and mission tunables."""

from dataclasses import dataclass
import json
from pathlib import Path

from roboat.autonomy.goto import finite
from roboat.localization.ekf import ThrustSpeedConfig
from roboat.localization.local_state import SpeedTable


CONFIG = Path(__file__).resolve().parents[2] / "config"
TASK_NUMBERS = {"gate": 1, "slalom": 2, "challenge_3": 3, "identify": 4, "deploy": 5,
                "launch": 6, "recover": 7, "return": 9}
# Optional top-level tunables: default and inclusive range. Older field files omit them.
OPTIONAL = {
    "association_gate_m": (1.15, 0.2, 5),
    "mission_timeout_s": (600, 10, 3600),
    "input_hold_timeout_s": (10, 0.5, 120),
    "search_timeout_s": (120, 1, 300),
    "estimator_hold_position_sigma_m": (2.0, 0.1, 50),
    "estimator_hold_heading_sigma_rad": (0.5, 0.01, 3.15),
    "estimator_slow_thrust": (0.22, 0.05, 1),
}


def require(test, label):
    if not test:
        raise ValueError(f"Invalid mission configuration: {label}.")


def number(value, low, high):
    return finite(value) and low <= value <= high


def document(path):
    with Path(path).open("rb") as stream:
        data = stream.read(32769)
    require(len(data) <= 32768, "file size")
    raw = json.loads(data)
    require(isinstance(raw, dict), "expected an object")
    return raw


@dataclass(frozen=True)
class Course:
    raw: dict
    length: float
    beam: float
    hull_id: str
    speed: SpeedTable
    thrust: ThrustSpeedConfig | None = None

    @property
    def tasks(self):
        return self.raw["tasks"]


def validate_raw(raw, length, beam):
    """Check a course document against the hull and fill optional defaults. Returns a new dict."""
    require(isinstance(raw, dict), "expected an object")
    raw = dict(raw)
    require(type(raw.get("version")) is int and raw["version"] >= 1, "version")
    require(raw.get("gps_free") is True, "gps_free must be true")
    require(type(raw.get("magnetometer")) is bool, "magnetometer")
    for key in ("course_id", "verification"):
        require(isinstance(raw.get(key), str) and raw[key].strip(), key)
    require(number(raw.get("thrust_limit"), 0.1, 1), "thrust limit")
    require(number(raw.get("cruise_thrust"), 0.05, raw["thrust_limit"]), "cruise thrust")
    require(number(raw.get("search_thrust"), 0.05, min(0.4, raw["thrust_limit"])), "search thrust")
    require(number(raw.get("search_spacing_m"), 0.5, 20), "search spacing")
    require(number(raw.get("buoy_radius_m"), 0.01, 2), "buoy radius")
    for key, (default, low, high) in OPTIONAL.items():
        raw.setdefault(key, default)
        require(number(raw[key], low, high), key.replace("_", " "))
    require(raw["estimator_slow_thrust"] <= raw["thrust_limit"], "estimator slow thrust above thrust limit")

    tasks = raw.get("tasks")
    require(isinstance(tasks, list) and 1 <= len(tasks) <= len(TASK_NUMBERS), "tasks")
    names = []
    for task in tasks:
        require(isinstance(task, dict) and isinstance(task.get("task"), str)
                and task["task"] in TASK_NUMBERS and task["task"] not in names, "task name")
        name = task["task"]
        names.append(name)
        require(number(task.get("timeout_s"), 1, 300) and task.get("fallback") in ("abort", "skip"), name)
        require("cruise_thrust" not in task or number(task["cruise_thrust"], 0.05, raw["thrust_limit"]),
                f"{name} cruise thrust")
        leg = task.get("transition")
        if leg is not None:
            require(isinstance(leg, dict) and number(leg.get("heading_deg"), 0, 360)
                    and (("distance_m" in leg) != ("duration_s" in leg))
                    and number(leg.get("distance_m", leg.get("duration_s")), 0.1, 100), f"{name} transition")
        if name == "gate":
            colors, width = task.get("colors"), task.get("width_m")
            require(isinstance(colors, list) and len(colors) == 2
                    and all(isinstance(c, str) and c for c in colors) and colors[0] != colors[1], "gate colors")
            require(isinstance(width, list) and len(width) == 2 and number(width[0], beam, 20)
                    and number(width[1], width[0], 20), "gate width")
            require(number(task.get("exit_m"), length / 2 + 0.5, 10), "gate exit")
        if name == "slalom":
            sides = task.get("sides")
            require(isinstance(task.get("color"), str) and task["color"] and isinstance(sides, list)
                    and 1 <= len(sides) <= 20 and all(s in ("port", "starboard") for s in sides)
                    and number(task.get("heading_deg"), 0, 360)
                    and number(task.get("min_spacing_m"), length, 30), "slalom")
        if name in ("gate", "slalom"):
            require(number(task.get("clearance_m"), 0.05, 3), f"{name} clearance")
        if name == "return":
            waypoints = task.get("waypoints_m")
            require(isinstance(waypoints, list) and len(waypoints) <= 20 and all(
                isinstance(p, list) and len(p) == 2 and all(number(v, -200, 200) for v in p) for p in waypoints
            ) and number(task.get("dock_radius_m"), 0.2, 3), "return")
            lane = task.get("lane")
            require(lane is None or (isinstance(lane, dict) and set(lane) == {"side", "offset_m", "beyond_m"}
                                     and lane["side"] in ("port", "starboard")
                                     and number(lane["offset_m"], beam, 50)
                                     and number(lane["beyond_m"], length, 20)), "return lane")
    return raw


def load_hull(path=CONFIG / "roboat-hull-reported.json"):
    hull = document(path)
    length, beam = hull.get("length_m"), hull.get("beam_m")
    require(number(length, 0.1, 10) and number(beam, 0.1, length), "hull dimensions")
    require(isinstance(hull.get("profile_id"), str) and hull["profile_id"], "hull profile")
    return length, beam, hull["profile_id"]


def load_course(course_path=CONFIG / "autonomy-course.json", speed_path=CONFIG / "autonomy-speed.json",
                hull_path=CONFIG / "roboat-hull-reported.json", thrust_path=CONFIG / "thrust-speed.json"):
    raw, speed = map(document, (course_path, speed_path))
    length, beam, hull_id = load_hull(hull_path)
    require(type(speed.get("version")) is int and speed["version"] >= 1, "version")
    raw = validate_raw(raw, length, beam)

    points = speed.get("points")
    require(speed.get("calibration") in ("placeholder_simulation_only", "practice_measured"), "speed calibration")
    require(isinstance(points, list) and 2 <= len(points) <= 32, "speed points")
    require(all(isinstance(p, list) and len(p) == 2 and number(p[0], 0, 1) and number(p[1], 0, 10)
                for p in points), "speed points")
    require(points[0] == [0, 0] and points[-1][0] == 1 and points[-1][1] > 0
            and all(a < b and u <= v for (a, u), (b, v) in zip(points, points[1:])), "speed interpolation")
    try:
        thrust = ThrustSpeedConfig.load(thrust_path)
    except (OSError, ValueError, TypeError) as error:
        raise ValueError(f"Invalid mission configuration: thrust model ({error}).") from error
    # The estimator predicts with the thrust model, so Real time needs both tables measured.
    calibration = (speed["calibration"] if thrust.calibration == "practice_measured"
                   else "placeholder_simulation_only")
    return Course(raw, length, beam, hull_id,
                  SpeedTable(speed["version"], calibration, tuple(map(tuple, points))), thrust)
