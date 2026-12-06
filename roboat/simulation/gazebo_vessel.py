"""Ground Control's Simulation vessel: Gazebo sensor files in, Pilot-approved PWM out.

The Gazebo file bridge (``python -m roboat.simulation.gazebo``) writes the
simulator's link status, pose, GPS, IMU and camera files into one output
directory. Pilot reads them here and publishes its post-allocation PWM back to
the Gazebo host watchdog over ROS 2. rclpy is imported only when a connected
simulator needs a command, so Ground Control runs without ROS. With no fresh
link the vessel is "No simulator connected" and every output is zero.
"""
from __future__ import annotations

import ipaddress
import math
import os
from pathlib import Path
import re
import threading
import time

from roboat.autonomy.goto import Fix, Point
from roboat.core.map_snapshot import read_map_record
from roboat.simulation.gazebo_bridge import DEFAULT_OUTPUT, DrivePwm, LinkStatus, read_link

NOT_CONNECTED = "No simulator connected"
# Gazebo GPS has no covariance unless the world sets one. Treat it as a simulated 0.1 m fix.
SIMULATED_ACCURACY_M = 0.1
MAX_NAVIGATION_AGE_S = 1.0
ROS_RETRY_S = 5.0
HOST_PATTERN = re.compile(r"(?=.{1,253}$)[a-zA-Z0-9](?:[a-zA-Z0-9.-]*[a-zA-Z0-9])?")


def parse_setting(text):
    """Return ``off``, ``local`` (auto) or a validated remote Gazebo host."""
    value = (text or "auto").strip()
    if value.lower() in ("off", "none", "disabled"):
        return "off"
    if value.lower() in ("auto", "local", "localhost"):
        return "local"
    try:
        ipaddress.ip_address(value)
    except ValueError:
        if not HOST_PATTERN.fullmatch(value):
            raise ValueError("--gazebo expects auto, off, an IP address or a DNS hostname") from None
    return value


def offline(detail=NOT_CONNECTED, now=None):
    return LinkStatus(False, "", 0, time.time() if now is None else now, 0, True, detail)


class RosDrivePublisher:
    """Lazily create one rclpy node that publishes Pilot PWM to the Gazebo host watchdog."""

    def __init__(self, host):
        self.host = host
        self.publisher = None
        self.failed_at = None
        self.error = None
        self._lock = threading.Lock()

    def _start(self):
        from roboat.simulation.gazebo_bridge import drive_publisher, peer_environment, ros_context

        if self.host != "local":
            # rclpy reads discovery settings from the environment when its context starts.
            os.environ.update(peer_environment(self.host))
        rclpy, context = ros_context()
        node = rclpy.create_node("roboat_pilot_gazebo", context=context)
        self.publisher = drive_publisher(node)

    def publish(self, drive, link):
        from roboat.simulation.gazebo_bridge import publish_drive

        with self._lock:
            if self.publisher is None:
                if self.failed_at is not None and time.monotonic() - self.failed_at < ROS_RETRY_S:
                    return False
                try:
                    self._start()
                except (ImportError, OSError, RuntimeError, ValueError) as error:
                    self.failed_at, self.error = time.monotonic(), str(error) or type(error).__name__
                    return False
                self.failed_at = self.error = None
            try:
                return publish_drive(self.publisher, drive, link)
            except Exception as error:  # rclpy raises its own types when the context shuts down.
                self.publisher, self.failed_at, self.error = None, time.monotonic(), str(error)
                return False


class GazeboVessel:
    """The only simulator Pilot drives. It never touches serial or hardware."""

    name = "Gazebo"

    def __init__(self, setting="auto", output_dir=None, *, publisher=None, clock=time.time):
        self.setting = parse_setting(setting)
        self.output_dir = Path(output_dir) if output_dir is not None else DEFAULT_OUTPUT
        self.clock = clock
        self.publisher = publisher if publisher is not None else RosDrivePublisher(self.setting)
        self._lock = threading.Lock()
        self._link = offline(self._idle_detail(), clock())

    @property
    def enabled(self):
        return self.setting != "off"

    @property
    def frames_dir(self):
        return self.output_dir / "frames"

    @property
    def imu_dir(self):
        return self.output_dir / "imu"

    @property
    def map_path(self):
        return self.output_dir / "boat-map.jsonl"

    def _idle_detail(self):
        if not self.enabled:
            return f"{NOT_CONNECTED} (Gazebo is off)"
        return NOT_CONNECTED

    def link(self, now=None):
        """Read the bridge heartbeat. Files are small; callers keep this out of Pilot's lock."""
        now = self.clock() if now is None else now
        status = read_link(self.output_dir, now) if self.enabled else offline(self._idle_detail(), now)
        if not status.online:
            status = offline(self._idle_detail(), now)
        with self._lock:
            self._link = status
        return status

    def status(self, now=None):
        """Cached link state for status replies. It never blocks on the filesystem."""
        now = self.clock() if now is None else now
        with self._lock:
            link = self._link
        connected = link.online and 0 <= now - link.capture_seconds < link.timeout_s
        detail = "Gazebo connected" if connected else link.detail if not link.online else NOT_CONNECTED
        error = getattr(self.publisher, "error", None)
        if connected and error:
            detail = f"Gazebo connected, commands unavailable: {error}"
        return {"name": self.name, "setting": self.setting, "connected": connected,
                "commands": connected and not error, "detail": detail,
                "host": None if self.setting in ("off", "local") else self.setting}

    def publish(self, drive: DrivePwm, link: LinkStatus):
        """Forward one Pilot-approved update. False means the simulator received nothing."""
        if not self.enabled or not link.online:
            return False
        return self.publisher.publish(drive, link)

    def navigation(self, now=None):
        """Return (Fix, heading_deg) from fresh Gazebo GPS and pose, or (None, None)."""
        now = self.clock() if now is None else now
        if not self.enabled or not self.link(now).online:
            return None, None
        gps = read_map_record(self.output_dir / "gps.jsonl")
        pose = read_map_record(self.output_dir / "pose.jsonl")
        if not fresh(gps, "gps", now) or not fresh(pose, "pose", now):
            return None, None
        data, motion = gps.data, pose.data
        heading = motion.get("heading_deg")
        speed = motion.get("ground_speed_mps")
        if not finite(heading) or not finite(speed):
            return None, None
        accuracy = data.get("horizontal_accuracy_m")
        course = motion.get("course_over_ground_deg")
        fix = Fix(Point(data.get("latitude_deg"), data.get("longitude_deg")), gps.capture_seconds,
                  accuracy if finite(accuracy) else SIMULATED_ACCURACY_M, speed,
                  course if finite(course) else None, valid=gps.valid and data.get("fix") is True)
        return fix, heading % 360

    def close(self):
        pass


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def fresh(record, kind, now):
    return (record is not None and record.kind == kind and record.valid
            and record.data.get("provenance") == "simulated"
            and now - MAX_NAVIGATION_AGE_S < record.capture_seconds <= now + 0.25)
