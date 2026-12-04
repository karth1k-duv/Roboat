"""Waypoint guidance and kinematics for a virtual vessel in still water."""

from collections import deque
import math
import threading
import time

from gate import GatePose, advance_pose, yaw_error
from roboat.core.drive_math import mix


DEFAULT_ANCHOR = (39.774, -86.176)
EARTH_RADIUS_M = 6371008.8
WORKER_NAME = "Automation virtual vessel"


def _number(value, low, high, label):
    if type(value) not in (int, float) or not low <= value <= high:
        raise ValueError(f"{label} must be a number between {low} and {high}.")
    return float(value)


def _coordinates(point, label):
    if isinstance(point, dict):
        lat, lon = point.get("lat"), point.get("lon")
    elif isinstance(point, (tuple, list)) and len(point) == 2:
        lat, lon = point
    else:
        raise ValueError(f"{label} must contain latitude and longitude.")
    return (_number(lat, -90, 90, f"{label} latitude"),
            _number(lon, -180, 180, f"{label} longitude"))


def to_local(lat, lon, anchor=DEFAULT_ANCHOR):
    """Project latitude and longitude in degrees to local east and north in meters."""
    anchor_lat, anchor_lon = anchor
    east = EARTH_RADIUS_M * math.cos(math.radians(anchor_lat)) * math.radians(math.remainder(lon - anchor_lon, 360))
    north = EARTH_RADIUS_M * math.radians(lat - anchor_lat)
    return east, north


def to_geo(east, north, anchor=DEFAULT_ANCHOR):
    """Convert east and north in meters to latitude and longitude in degrees."""
    anchor_lat, anchor_lon = anchor
    lat = anchor_lat + math.degrees(north / EARTH_RADIUS_M)
    lon = anchor_lon + math.degrees(east / (EARTH_RADIUS_M * math.cos(math.radians(anchor_lat))))
    return lat, math.remainder(lon, 360)


class VirtualVessel:
    """Deterministic vessel advanced by the caller. Speed limit is a thrust fraction."""

    def __init__(self, anchor=None, *, arrival_radius_m=2.0, max_speed=0.5, power=100):
        self.anchor = DEFAULT_ANCHOR if anchor is None else _coordinates(anchor, "Anchor")
        self.arrival_radius_m = _number(arrival_radius_m, 0.5, 50, "Arrival radius in meters")
        self.speed_limit = _number(max_speed, 0.05, 1.0, "Speed limit (forward thrust fraction)")
        if type(power) is not int or not 1 <= power <= 100:
            raise ValueError("Power must be an integer percentage between 1 and 100.")
        self.power = power
        self.waypoints = []
        self.local_waypoints = []
        self.trail = deque(maxlen=600)
        self._reset("idle")

    def to_local(self, lat, lon):
        return to_local(lat, lon, self.anchor)

    def to_geo(self, east, north):
        return to_geo(east, north, self.anchor)

    def _reset(self, status):
        self.pose = GatePose(0.0, 0.0, 0.0)
        self.waypoint_index = 0
        self.status = status
        self.trail.clear()
        self.trail_distance = 0.0
        self.position_sigma_m = 0.5
        self.virtual_pwm = (0, 0)
        self.elapsed_s = 0.0

    def set_plan(self, waypoints, arrival_radius_m=None, speed_limit=None, anchor=None):
        if not isinstance(waypoints, list) or not 1 <= len(waypoints) <= 50:
            raise ValueError("A plan must contain 1 to 50 waypoints in a list.")
        origin = self.anchor if anchor is None else _coordinates(anchor, "Anchor")
        radius = self.arrival_radius_m if arrival_radius_m is None else _number(
            arrival_radius_m, 0.5, 50, "Arrival radius in meters",
        )
        limit = self.speed_limit if speed_limit is None else _number(
            speed_limit, 0.05, 1.0, "Speed limit (forward thrust fraction)",
        )
        points = []
        local_points = []
        for index, point in enumerate(waypoints, 1):
            geo = _coordinates(point, f"Waypoint {index}")
            local = to_local(*geo, origin)
            if math.hypot(*local) > 2000:
                raise ValueError(f"Waypoint {index} must be within 2000 m of the anchor.")
            points.append(geo)
            local_points.append(local)

        self.anchor = origin
        self.arrival_radius_m = radius
        self.speed_limit = limit
        self.waypoints = points
        self.local_waypoints = local_points
        self._reset("ready")

    def start(self):
        if not self.waypoints:
            raise ValueError("Send a waypoint plan before starting.")
        if self.waypoint_index == len(self.waypoints):
            raise ValueError("Send a new waypoint plan to run again.")
        self.status = "running"

    def pause(self):
        if self.status == "running":
            self.status = "paused"
            self.virtual_pwm = (0, 0)

    def stop(self):
        self.status = "stopped"
        self.virtual_pwm = (0, 0)

    def _offset(self):
        if self.waypoint_index < len(self.local_waypoints):
            east, north = self.local_waypoints[self.waypoint_index]
            return east - self.pose.x, north - self.pose.y
        return None

    def _skip_arrived(self):
        offset = self._offset()
        while offset is not None and math.hypot(*offset) <= self.arrival_radius_m:
            self.waypoint_index += 1
            offset = self._offset()
        if offset is None:
            self.status = "complete"
            self.virtual_pwm = (0, 0)
        return offset

    def step(self, dt):
        if type(dt) not in (int, float) or not 0 < dt < math.inf:
            raise ValueError("Time step must be finite and greater than zero.")
        self._step(min(dt, 0.2))
        return self.state()

    def _step(self, dt):
        if self.status != "running":
            return
        offset = self._skip_arrived()
        if offset is None:
            return
        east, north = offset
        error = yaw_error(math.atan2(east, north) - self.pose.heading)
        turn = max(-0.6, min(0.6, 1.2 * error))
        slowdown = max(0.35, min(1.0, math.hypot(east, north) / (3 * self.arrival_radius_m)))
        forward = self.speed_limit * max(0.0, math.cos(error)) * slowdown
        self.virtual_pwm = mix(forward, turn, self.power)
        next_pose = advance_pose(self.pose, self.virtual_pwm, dt, current=0.0)
        distance = math.hypot(next_pose.x - self.pose.x, next_pose.y - self.pose.y)
        self.pose = next_pose
        self.elapsed_s += dt
        self.position_sigma_m += 0.05 * distance + 0.01 * dt
        self.trail_distance += distance
        if self.trail_distance >= 0.5:
            self.trail.append(self.to_geo(self.pose.x, self.pose.y))
            self.trail_distance %= 0.5
        self._skip_arrived()

    def state(self):
        lat, lon = self.to_geo(self.pose.x, self.pose.y)
        offset = self._offset()
        return {
            "mode": "virtual",
            "motor_output": False,
            "status": self.status,
            "anchor": dict(zip(("lat", "lon"), self.anchor)),
            "pose": {
                "lat": lat, "lon": lon, "east_m": self.pose.x, "north_m": self.pose.y,
                "heading_rad": self.pose.heading, "heading_deg": math.degrees(self.pose.heading) % 360,
            },
            "waypoints": [dict(zip(("lat", "lon"), waypoint)) for waypoint in self.waypoints],
            "waypoint_index": self.waypoint_index,
            "arrival_radius_m": self.arrival_radius_m,
            "speed_limit": self.speed_limit,
            "position_sigma_m": round(self.position_sigma_m, 3),
            "distance_to_waypoint_m": None if offset is None else math.hypot(*offset),
            "trail": [list(point) for point in self.trail],
            "virtual_pwm": list(self.virtual_pwm),
            "estimated_speed_mps": round(0.9 * sum(self.virtual_pwm) / 255, 3),
            "elapsed_s": self.elapsed_s,
        }


class AutomationRunner:
    """Own a virtual vessel and tick it only while a plan is running."""

    def __init__(self, anchor_provider=None, rate_hz=10):
        if type(rate_hz) not in (int, float) or not 0 < rate_hz < math.inf:
            raise ValueError("Automation rate must be finite and greater than zero.")
        self._period = 1 / rate_hz
        self._anchor_provider = anchor_provider
        self._vessel = VirtualVessel()
        self._lock = threading.Lock()
        # Serialize commands through the join while allowing the worker to take the state lock.
        self._commands = threading.Lock()
        self._wake = threading.Event()
        self._worker = None
        self._closed = False

    def _join_worker(self):
        if self._worker is not None:
            self._worker.join()
            with self._lock:
                self._worker = None

    def _require_open(self):
        if self._closed:
            raise ValueError("Automation is closed.")

    def plan(self, body):
        if not isinstance(body, dict):
            raise ValueError("Send a JSON object with waypoints.")
        waypoints = body.get("waypoints")
        if not isinstance(waypoints, list) or not all(isinstance(point, dict) for point in waypoints):
            raise ValueError("Waypoints must be a list of objects with lat and lon.")
        anchor = body.get("anchor")
        if "anchor" in body and not isinstance(anchor, dict):
            raise ValueError("Anchor must be an object with lat and lon.")
        options = {}
        for key, low, high, label in (
            ("arrival_radius_m", 0.5, 50, "Arrival radius in meters"),
            ("speed_limit", 0.05, 1.0, "Speed limit (forward thrust fraction)"),
        ):
            if key in body:
                options[key] = _number(body[key], low, high, label)

        with self._commands:
            self._require_open()
            if anchor is None and self._anchor_provider is not None:
                anchor = self._anchor_provider()
            vessel = VirtualVessel(anchor)
            vessel.set_plan(waypoints, **options)
            with self._lock:
                self._wake.set()
                self._vessel = vessel
            self._join_worker()
            return self.state()

    def start(self):
        with self._commands:
            self._require_open()
            with self._lock:
                already_running = self._vessel.status == "running"
            if not already_running:
                self._join_worker()
                with self._lock:
                    self._vessel.start()
                    self._wake.clear()
                    self._worker = threading.Thread(target=self._run, name=WORKER_NAME, daemon=True)
                    self._worker.start()
            return self.state()

    def _run(self):
        last = time.monotonic()
        while not self._wake.wait(self._period):
            with self._lock:
                if self._wake.is_set() or self._vessel.status != "running":
                    return
                now = time.monotonic()
                self._vessel._step(min(now - last, 0.2))
                last = now
                if self._vessel.status != "running":
                    return

    def pause(self):
        with self._commands:
            with self._lock:
                self._vessel.pause()
                self._wake.set()
            self._join_worker()
            return self.state()

    def stop(self):
        with self._commands:
            return self._stop()

    def _stop(self):
        with self._lock:
            self._vessel.stop()
            self._wake.set()
        self._join_worker()
        return self.state()

    def state(self):
        with self._lock:
            if not self._vessel.waypoints and self._anchor_provider is not None:
                anchor = self._anchor_provider()
                if anchor is not None:
                    self._vessel.anchor = _coordinates(anchor, "Anchor")
            state = self._vessel.state()
            state["worker_running"] = self._worker is not None and self._worker.is_alive()
            return state

    def close(self):
        with self._commands:
            self._closed = True
            self._stop()
