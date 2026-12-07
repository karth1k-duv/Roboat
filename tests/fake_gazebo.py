"""Deterministic Gazebo test double for Pilot: a fake bridge link plus a minimal kinematic hull.

It implements the GazeboVessel interface Pilot uses (link, status, publish,
navigation) without ROS or files. It is not a simulator product.
"""

import json
import math
from pathlib import Path
import time

from roboat.autonomy.goto import Fix, Point
from roboat.simulation.gazebo_bridge import DrivePwm, LinkStatus

EARTH_RADIUS_M = 6371008.8
ANCHOR = (39.774, -86.176)


def to_geo(east, north, anchor=ANCHOR):
    """Local east/north meters to latitude/longitude degrees."""
    lat = anchor[0] + math.degrees(north / EARTH_RADIUS_M)
    lon = anchor[1] + math.degrees(east / (EARTH_RADIUS_M * math.cos(math.radians(anchor[0]))))
    return lat, math.remainder(lon, 360)


def point(east=0, north=0):
    return Point(*to_geo(east, north))


class FakeGazebo:
    name = "Gazebo"

    def __init__(self, *, clock=time.time, connected=True, session="fake-session", setting="local",
                 frames_dir=None, imu_dir=None, map_path=None, link_timeout_s=0.35):
        self.clock = clock
        self.connected = connected
        self.session = session
        self.setting = setting
        self.frames_dir, self.imu_dir, self.map_path = frames_dir, imu_dir, map_path
        self.link_timeout_s = link_timeout_s
        self.needs_neutral = False
        self.east = self.north = 0.0
        self.heading_rad = 0.0  # Clockwise from north.
        self.speed = 0.0
        self.drive = DrivePwm()
        self.updated = None
        self.published = []
        self.publish_calls = 0

    @property
    def enabled(self):
        return self.setting != "off"

    def link(self, now=None):
        now = self.clock() if now is None else now
        if not (self.enabled and self.connected):
            return LinkStatus(False, "", 0, now, 0, True, "No simulator connected")
        return LinkStatus(True, self.session, 1, now, self.link_timeout_s, self.needs_neutral, "Gazebo connected")

    def status(self, now=None):
        connected = self.enabled and self.connected
        return {"name": self.name, "setting": self.setting, "connected": connected, "commands": connected,
                "detail": "Gazebo connected" if connected else "No simulator connected", "host": None}

    def publish(self, drive, link):
        self.publish_calls += 1
        if not (self.enabled and self.connected) or not link.online or link.session != self.session:
            return False
        self._advance(self.clock())
        self.drive = drive
        self.published.append(drive)
        return True

    def _advance(self, now):
        if self.updated is not None and now > self.updated:
            dt = min(now - self.updated, 0.2)
            axes = self.drive.axes
            left = max(-255, min(255, axes[0] + axes[2])) / 255
            right = max(-255, min(255, axes[1] + axes[3])) / 255
            self.heading_rad = math.atan2(math.sin(self.heading_rad + 0.8 * (left - right) * dt),
                                          math.cos(self.heading_rad + 0.8 * (left - right) * dt))
            self.speed = 0.9 * (left + right)
            self.east += self.speed * math.sin(self.heading_rad) * dt
            self.north += self.speed * math.cos(self.heading_rad) * dt
        self.updated = now

    def navigation(self, now=None):
        now = self.clock() if now is None else now
        if not (self.enabled and self.connected):
            return None, None
        self._advance(now)
        heading = math.degrees(self.heading_rad) % 360
        course = (heading + (180 if self.speed < 0 else 0)) % 360
        return Fix(point(self.east, self.north), now, 0.1, abs(self.speed), course), heading

    def disconnect(self):
        self.connected = False

    def reconnect(self, session):
        self.connected, self.session = True, session

    def close(self):
        pass


class FakeGazeboFiles:
    """Write the Gazebo bridge's ZED yaw window and boat-map files from the mission harness hull.

    The Pilot mission worker reads these exactly as it reads the real ZED and perception files.
    """

    def __init__(self, directory, camera, *, pose=None):
        from mission_harness import GAZEBO_LAGS_S, GatePose, LaggedHull

        self.hull = LaggedHull(*GAZEBO_LAGS_S)
        self.imu_dir = Path(directory) / "imu"
        self.imu_dir.mkdir(parents=True, exist_ok=True)
        self.map_path = Path(directory) / "boat-map.jsonl"
        self.camera = camera
        self.pose = pose or GatePose(0, 0, 0)
        self.rows = []
        self.sequence = 0
        self.updated = None

    def step(self, now, applied):
        from mission_harness import yaw_error

        dt = 0 if self.updated is None else min(0.1, now - self.updated)
        self.updated = now
        previous, self.pose = self.pose, self.hull.advance(self.pose, applied, dt, current=0.0)
        rate = math.degrees(yaw_error(self.pose.heading - previous.heading)) / dt if dt else 0.0
        self.sequence += 1
        # The yaw window stores rotation about up (counterclockwise); the hull heading is clockwise.
        self.rows = [row for row in self.rows if row[1] >= now - 0.65] + [[self.sequence, now, int(now * 1e9), -rate]]
        (self.imu_dir / "zed1-yaw.json").write_text(json.dumps({
            "schema_version": 1, "stream_id": "fake-gazebo", "source": "zed1", "revision": "test",
            "serial_number": None, "samples": self.rows, "magnetometer": None}), encoding="utf-8")
        record = self.camera.capture(self.pose, now, "fake-gazebo")
        if record is not None:
            self.map_path.write_text(record.to_json() + "\n", encoding="utf-8")
