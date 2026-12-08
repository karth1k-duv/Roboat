"""Serve the local pilot page and relay its commands to the Arduino over USB."""

import argparse
from collections import deque
from dataclasses import asdict, dataclass, field, replace
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import IPv4Address, IPv4Network
import json
import logging
import math
import os
from pathlib import Path
import re
import secrets
import signal
import ssl
import stat
import sys
import threading
import time

from actuator import ActuatorInterlock, ActuatorRejected
from camera_preview import (
    CameraPreview, DEFAULT_EXPORT_ENCODING, DEFAULT_EXPORT_FPS, DEFAULT_PREVIEW_FPS, EXPORT_ENCODINGS,
    SharedJpegPreview, ZED_PROFILES, export_rate, frame_rate, preview_rate,
)
from roboat.autonomy.goto import (
    COURSE_MIN_SPEED_MPS, FORWARD_CONFIRMATION_S, MAX_FIX_AGE_S,
    Fix, Guidance, HeadingEstimate, Point, distance_bearing, fix_problem, inside_polygon,
)
from roboat.autonomy.allocation import MOTOR_SETS, AllocationModel, allocate
import roboat.autonomy.compass as compass
from roboat.autonomy.navigation import read_geofence, read_gps, read_imu_sample, read_yaw
from roboat.autonomy.pilot_mission import MISSION_MAX_RUN, MissionRun, run_local_mission
from roboat.core.drive_math import MAX_BUDGET_AMPS, MAX_TRIM, MOTOR_MODEL_AMPS, mix
from roboat.core.gcs_gateway import GcsGateway, finite, host_alias, lab_route, listener_host, mapping, same_origin_browser
from roboat.core.map_snapshot import read_map_snapshot
from roboat.core.mounts import DEFAULT_ACTIVE_PATH, REPO_DEFAULT, MountConflict, MountStore
from roboat.core.sensor_settings import (
    SensorSettingsStore, SettingsConflict, decode as decode_sensor_settings, default_path as sensor_settings_path,
    defaults as sensor_defaults,
)
from roboat.core.tuning import (
    MAX_REQUEST_BYTES as TUNING_REQUEST_LIMIT, TuningConflict, TuningStore, UnknownSection,
    decode as decode_tuning, default_path as tuning_path,
)
from roboat.sensors.oak_imu import IMU_STALE_SECONDS
from roboat.missions.mission_config import CONFIG as MISSION_CONFIG, load_course as load_mission_course
from roboat.localization.gyro_calibration import GyroCalibrator
from roboat.missions.runner import Mission, thrust_record
from roboat.missions.tuning import MissionTuning
import roboat.ros.pilot_bridge as ros_bridge
from roboat.simulation.gazebo_bridge import DrivePwm
from roboat.simulation.gazebo_vessel import GazeboVessel
from roboat.core.tile_cache import DEFAULT_URL, PREFETCH_ROUTE, SATELLITE_ROUTE, TileCache, parse_tile_path, tile_url_host
from roboat.telemetry.gcs_sources import CAMERA_FIELDS, zed_imu_status


WEB = Path(__file__).resolve().parent / "web"
OAK_DEPTH_JPEG = "/api/camera/oak-depth.jpg"
OAK_DEPTH_JSON = "/api/camera/oak-depth.json"
SENSOR_SETTINGS_ROUTE = "/api/gcs/sensor-settings"
TUNING_ROUTE = "/api/gcs/tuning"
SETTINGS_CAMERAS = {
    "zed1": "/api/camera/1.jpg", "zed2": "/api/camera/2.jpg",
    "oak_color": "/api/camera/oak.jpg", "oak_depth": OAK_DEPTH_JPEG,
}
DEPTH_METADATA_LIMIT = 64 * 1024
CAMERA_STREAM_TIMEOUT = 5.0
ZED_DEPTH_REASON = "ZED depth needs the ZED SDK (not installed)"
# Operator names for --camera 1 and 2 (ROBOAT_ZED1, ROBOAT_ZED2); keys stay zed1/zed2.
ZED_NAMES = {1: "ZED front", 2: "ZED rear"}
# Mount ids (config/sensor-mounts.json) that name the exported frame files for perception.
ZED_CAMERA_IDS = {1: "zed_front", 2: "zed_rear"}
PAGES = {
    "/": ("index.html", "text/html"),
    "/app.js": ("app.js", "text/javascript"),
    "/bindings.js": ("bindings.js", "text/javascript"),
    "/dashboard.js": ("dashboard.js", "text/javascript"),
    "/style.css": ("style.css", "text/css"),
    "/gcs-shell.css": ("gcs-shell.css", "text/css"),
    "/gcs-testing.css": ("gcs-testing.css", "text/css"),
    "/gcs-sensors.css": ("gcs-sensors.css", "text/css"),
    "/gcs-automation.css": ("gcs-automation.css", "text/css"),
    "/gcs-mounts.css": ("gcs-mounts.css", "text/css"),
    "/gcs-shell.js": ("gcs-shell.js", "text/javascript"),
    "/gcs-client.js": ("gcs-client.js", "text/javascript"),
    "/gcs-testing.js": ("gcs-testing.js", "text/javascript"),
    "/gcs-sensors.js": ("gcs-sensors.js", "text/javascript"),
    "/gcs-automation.js": ("gcs-automation.js", "text/javascript"),
    "/gcs-mounts.js": ("gcs-mounts.js", "text/javascript"),
    "/gcs-compass.js": ("gcs-compass.js", "text/javascript"),
    "/fonts/InterVariable.woff2": ("fonts/InterVariable.woff2", "font/woff2"),
    "/fonts/Inter-OFL.txt": ("fonts/Inter-OFL.txt", "text/plain"),
    "/gcs-sensor-settings.js": ("gcs-sensor-settings.js", "text/javascript"),
    "/gcs-tuning.js": ("gcs-tuning.js", "text/javascript"),

}
BROWSER_TIMEOUT = 0.35
ARMED_IDLE_TIMEOUT = 60.0
SERIAL_PERIOD = 0.05
SERIAL_TIMEOUT = 0.08
SERIAL_STALE = 0.25
UNO_RESET_SECONDS = 2.2
UNO_MONITOR_RETRY_SECONDS = 2.0
UNO_MONITOR_TIMEOUT = SERIAL_PERIOD / 2
STOP, ARM, DRIVE = range(3)
ACTUATOR_REST_POSITION = "B"
REPLY = re.compile(rb"OK1 ([0-9]{1,6}) ([01]) (-?[0-9]{1,3}) (-?[0-9]{1,3})( S1)?( U1)?\r?\n")
U92_REPLY = re.compile(rb"OKU ([0-9]{1,6}) (-?[0-9]{1,3}) (-?[0-9]{1,3})\r?\n")
ACTUATOR_REPLY = re.compile(rb"OKS ([0-9]{1,6}) ([AB]) ([01])\r?\n")
GOTO_PERIOD = 0.1
COMPASS_CALIBRATION_SECONDS = 60.0
GOTO_HEARTBEAT_TIMEOUT = 1.0
GOTO_COMMAND_TIMEOUT = 0.3
GOTO_MAX_RUN = 300.0
GOTO_MAX_RANGE = 200.0


class Rejected(Exception):
    def __init__(self, status, message):
        self.status = status
        self.message = message


@dataclass
class GoToRun:
    guidance: Guidance
    token: str
    started: float
    heartbeat: float | None
    last_tick: float
    polygon: tuple
    estimator: HeadingEstimate = field(default_factory=lambda: HeadingEstimate(use_magnetometer=True))
    # Guidance section of the shared tuning: live gains apply during the run, others at the next start.
    tuning: MissionTuning | None = None
    status: str = "starting"
    reason: str | None = None
    heading: float | None = None
    heading_source: str | None = None
    ended: float | None = None


@dataclass
class RosRun:
    """An operator-started run that lets ROS 2 /roboat/cmd_vel request Pilot drive."""

    token: str
    started: float
    last_command: float
    heartbeat: float | None = None
    request: ros_bridge.VelocityRequest | None = None
    commands: int = 0
    status: str = "waiting"
    reason: str | None = None
    ended: float | None = None
    # Guidance allocation latched at start, the same model missions use to express their output.
    allocation: AllocationModel | None = None


class Control:
    def __init__(
        self, max_power, simulated, max_total_pwm=None, budget_amps=MAX_BUDGET_AMPS,
        *, pilot_password, simulation_only=False, simulator=None,
    ):
        self.max_power = max_power
        self.max_total_pwm = 2 * max_power if max_total_pwm is None else max_total_pwm
        self.max_budget_amps = budget_amps
        self.budget_amps = budget_amps
        self.simulated = simulated
        self.simulation_only = simulation_only
        # Simulation drives only Gazebo. With no fresh Gazebo link every output is zero.
        self.simulator = simulator if simulator is not None else GazeboVessel("off")
        self.actuator = ActuatorInterlock()
        self.pilot_password = pilot_password
        self.lock = threading.RLock()
        self.mode_request = None
        self.wake_link = threading.Event()
        self.poll_link = threading.Event()
        self.lease = None
        self.propulsion_generation = 0
        self.servo_generation = 0
        self.servo_epoch = 0
        self.stop_pending = False
        self.last_drive = 0.0
        self.link_paused = False
        self.sequence = 0
        self.target = (0, 0)
        self.last_ack = None
        self.motor_sample_seconds = None
        self.firmware_armed = False
        self.applied = (0, 0)
        # U92 ESCs on D10/D11: commanded separately, neutral unless driving.
        self.u92_target = (0, 0)
        self.u92_applied = (0, 0)
        self.u92_available = False
        self._clear_uno("Uno not connected: no Arduino port configured.")
        self.drive_neutral = False
        self.drive_limits = None
        self.autopilot = None
        self.local_mission = None
        # Quiet gyro read while no mission runs, for the next mission's starting bias.
        self.gyro_calibrator = GyroCalibrator()
        self.ros_run = None
        self.ros_bridge_ready = False
        self.mission_course_path = MISSION_CONFIG / "autonomy-course.json"
        self.mission_speed_path = MISSION_CONFIG / "autonomy-speed.json"
        self.mission_evidence_dir = None
        self.mission_evidence = deque()
        # Ground Control's TuningStore (server --tuning). None reads ROBOAT_TUNING, STATE_DIRECTORY or home.
        self.tuning_store = None
        self.mission_power = 0
        self.nav_fix = None
        self.sim_heading = None
        self.sim_track = deque(maxlen=300)
        self.sim_sequence = 0
        self.geofence_path = None
        self.compass_path = None
        self.compass_file_lock = threading.Lock()
        self.compass = None
        self.compass_session = None
        self.compass_heading = None
        self.compass_capture = None
        self.compass_source = None
        self.compass_reason = "Not calibrated. Start a magnetometer calibration in Settings."
        self.compass_saved_updates = 0
        self.last_alignment_fix = None
        self.last_forward = 0.0
        self.forward_since = None
        self.forward_fix = None
        self.forward_fix_count = 0

    def _clear_uno(self, reason):
        self.uno_last_ack = None
        self.uno = {
            "mode": None, "reason": reason,
            "firmware_armed": None, "applied": None, "u92_applied": None,
            "supports_actuator": None, "supports_u92": None,
            "last_reply_seconds": None, "warning": None,
        }

    def _disarm(self, reason="Stopped by the pilot.", *, operator=False):
        self.propulsion_generation += 1
        self.servo_generation += 1
        self.servo_epoch += 1
        self.stop_pending = True
        self.poll_link.set()
        self._end_goto(reason)
        self._end_mission(reason, operator=operator)
        self._end_ros(reason)
        self.lease = None
        self.link_paused = False
        self._set_targets((0, 0), (0, 0))
        self.actuator.reset()

    def _check_deadlines(self):
        now = time.monotonic()
        if self.last_ack is not None and now - self.last_ack >= SERIAL_STALE:
            self.last_ack = None
            self.motor_sample_seconds = None
            self.firmware_armed = False
            self.applied = (0, 0)
            self._disarm("Motor link timed out.")
        if self.lease is not None and now >= self.last_drive + BROWSER_TIMEOUT:
            if now >= self.last_drive + ARMED_IDLE_TIMEOUT:
                self._disarm("Pilot link lost for 60 s. Disarmed.")
            else:
                self._end_goto("Pilot link timed out.")
                self._end_mission("Pilot link timed out.")
                self._end_ros("Pilot link timed out.")
                self._set_targets((0, 0), (0, 0))
                self.link_paused = True
        if self._goto_active:
            run = self.autopilot
            reason = None
            heartbeat = run.started if run.heartbeat is None else run.heartbeat
            if self.lease is None or not self.firmware_armed:
                reason = "Pilot drive is disarmed."
            elif now >= heartbeat + GOTO_HEARTBEAT_TIMEOUT:
                reason = "Go-to-point heartbeat timed out."
            elif now >= run.started + GOTO_MAX_RUN:
                reason = "Maximum run time reached."
            elif error := fix_problem(self.nav_fix, time.time(), require_recent_gst=not self.simulated):
                reason = error
            elif now >= run.last_tick + GOTO_COMMAND_TIMEOUT:
                reason = "Go-to-point guidance timed out."
            if reason:
                self._end_goto(reason)
        if self._mission_active:
            run = self.local_mission
            heartbeat = run.started if run.heartbeat is None else run.heartbeat
            if self.lease is None or not self.firmware_armed:
                self._end_mission("Pilot drive is disarmed.")
            elif now >= heartbeat + GOTO_HEARTBEAT_TIMEOUT:
                self._end_mission("Mission heartbeat timed out.")
            elif now >= run.started + MISSION_MAX_RUN:
                self._end_mission("Maximum mission time reached.")
            elif now >= run.last_tick + GOTO_COMMAND_TIMEOUT:
                self._end_mission("Mission guidance timed out.")
            elif self.target != (0, 0) or self.u92_target != (0, 0):
                wall = time.time()
                if not run.mission.state.valid(wall) or not run.mission.memory.current(wall):
                    self._neutral_mission()
        if self._ros_active:
            run = self.ros_run
            heartbeat = run.started if run.heartbeat is None else run.heartbeat
            if self.lease is None or not self.firmware_armed:
                self._end_ros("Pilot drive is disarmed.")
            elif now >= heartbeat + GOTO_HEARTBEAT_TIMEOUT:
                self._end_ros("ROS drive heartbeat timed out.")
            elif now >= run.started + MISSION_MAX_RUN:
                self._end_ros("Maximum ROS drive time reached.")
            elif now >= run.last_command + GOTO_COMMAND_TIMEOUT and (self.target != (0, 0)
                                                                    or self.u92_target != (0, 0)):
                # A lapse in /roboat/cmd_vel holds neutral; the run continues for a fresh command.
                run.status, run.reason = "holding", "Waiting for a fresh ROS command."
                self._neutral_mission()
        servo_lease = self.actuator.lease
        self.actuator.expire(now)
        if servo_lease != self.actuator.lease:
            self.servo_generation += 1

    def _status(self):
        online = self.last_ack is not None
        uno_age = None if self.uno_last_ack is None else time.monotonic() - self.uno_last_ack
        uno = {**self.uno, "age_seconds": uno_age}
        uno["connected"] = uno_age is not None and uno_age < SERIAL_STALE and uno["reason"] is None
        if uno["reason"] is None and not uno["connected"]:
            uno["reason"] = "Uno not connected: serial reply timed out."
        estimated_left = abs(self.applied[0]) * MOTOR_MODEL_AMPS / 255
        estimated_right = abs(self.applied[1]) * MOTOR_MODEL_AMPS / 255
        return {
            "online": online,
            "armed": self.lease is not None,
            "link_paused": self.link_paused,
            "firmware_armed": self.firmware_armed,
            "left": self.applied[0],
            "right": self.applied[1],
            "requested_left_pwm": self.target[0],
            "requested_right_pwm": self.target[1],
            "u92_available": self.u92_available,
            "u92_left": self.u92_applied[0],
            "u92_right": self.u92_applied[1],
            "requested_u92_left_pwm": self.u92_target[0],
            "requested_u92_right_pwm": self.u92_target[1],
            "motor_sample_seconds": self.motor_sample_seconds,
            "max_power": self.max_power,
            "max_total_pwm": self.max_total_pwm,
            "motor_model_amps": MOTOR_MODEL_AMPS,
            "max_budget_amps": self.max_budget_amps,
            "budget_amps": self.budget_amps,
            "estimated_amps_left": round(estimated_left, 2) if online else None,
            "estimated_amps_right": round(estimated_right, 2) if online else None,
            "estimated_amps_total": round(estimated_left + estimated_right, 2) if online else None,
            "simulated": self.simulated,
            "mode_transition": self.mode_request is not None,
            "drive_source": self._drive_source(),
            "uno": uno,
            "actuator": self.actuator.status(),
            "servo_epoch": self.servo_epoch,
            "simulator": self.simulator.status() if self.simulated else None,
        }

    def _drive_source(self):
        return ("mission" if self._mission_active else "goto" if self._goto_active
                else ros_bridge.ROS_DRIVE_SOURCE if self._ros_active else "manual")

    def status(self):
        with self.lock:
            self._check_deadlines()
            return self._status()

    def change_mode(self, mode):
        if mode not in ("simulation", "realtime"):
            raise Rejected(400, "Choose Simulation or Real time.")
        if self.simulation_only and mode == "realtime":
            raise Rejected(409, "This preview is Simulation only.")
        requested = mode == "simulation"
        with self.lock:
            if self.mode_request is not None:
                if requested != self.mode_request:
                    raise Rejected(409, "Wait for the current mode change.")
            elif requested != self.simulated:
                self.serial_lost("Pilot mode changed.")
                self.nav_fix = None
                self.sim_heading = None
                self.sim_track.clear()
                self._clear_uno("Uno not connected: Pilot is changing mode.")
                self.mode_request = requested
                self.wake_link.set()
                self.poll_link.set()
            return self._status()

    def select_link_mode(self):
        with self.lock:
            if self.mode_request is not None:
                self.simulated = self.mode_request
                self.mode_request = None
            self.wake_link.clear()
            return self.simulated

    def arm(self):
        with self.lock:
            self._check_deadlines()
            if self.last_ack is None:
                raise Rejected(503, "Waiting for the Arduino.")
            if self.lease is not None or self.firmware_armed or self.stop_pending or self.mode_request is not None:
                raise Rejected(409, "Controls are busy. Wait for neutral or press Stop.")
            self._cancel_compass()
            self.lease = secrets.token_urlsafe(18)
            self.propulsion_generation += 1
            self.last_drive = time.monotonic()
            self.link_paused = False
            self.sequence = 0
            self.drive_neutral = False
            return {**self._status(), "lease": self.lease}

    def drive(self, body):
        sequence = body.get("seq")
        forward, turn, power = (body.get(key) for key in ("forward", "turn", "power"))
        total_pwm = body.get("total_pwm", self.max_total_pwm)
        budget_amps = body.get("budget_amps", self.max_budget_amps)
        trim = body.get("trim", 0)
        u92_trim = body.get("u92_trim", 0)
        motors = body.get("motors", "all")
        if (
            type(sequence) is not int
            or not 1 <= sequence <= 2**53 - 1
            or any(
                type(axis) not in (int, float)
                or not -1 <= axis <= 1
                for axis in (forward, turn)
            )
            or type(power) is not int
            or not 0 <= power <= 100
            or type(total_pwm) is not int
            or not 0 <= total_pwm <= 200
            or type(budget_amps) not in (int, float)
            or not 0 <= budget_amps <= MAX_BUDGET_AMPS
            or any(type(value) is not int or not -MAX_TRIM <= value <= MAX_TRIM for value in (trim, u92_trim))
            or motors not in MOTOR_SETS
        ):
            raise Rejected(400, "Invalid drive command.")
        with self.lock:
            self._check_deadlines()
            if self.lease is None or self.lease != body.get("lease"):
                raise Rejected(409, "Control ended. Arm again to drive.")
            if sequence <= self.sequence:
                # A delayed packet can never undo a newer neutral command.
                return self._status()
            self.sequence = sequence
            self.last_drive = time.monotonic()
            self.drive_neutral = not (forward or turn)
            if self._mission_active and not self.drive_neutral:
                self._disarm("Manual input canceled the mission. Arm again to drive.", operator=True)
                return self._status()
            if self._goto_active and not self.drive_neutral:
                self._disarm("Manual input canceled Go to point. Arm again to drive.")
                return self._status()
            if self._ros_active and not self.drive_neutral:
                self._disarm("Manual input canceled the ROS drive. Arm again to drive.")
                return self._status()
            if self.link_paused and (forward or turn):
                # After a lapse, thrust resumes only after one neutral packet, so a stale
                # or still-held command cannot restart the motors on its own.
                self._set_targets((0, 0), (0, 0))
                return self._status()
            self.link_paused = False
            self.drive_limits = total_pwm, budget_amps, trim, u92_trim, motors
            self.mission_power = power
            if (self._mission_active or self._ros_active) and power == 0:
                self._set_targets((0, 0), (0, 0))
            if not (self._goto_active or self._mission_active or self._ros_active):
                self._apply_drive(forward, turn, power)
            return self._status()

    def _set_targets(self, target, u92_target):
        if target == u92_target == (0, 0):
            self.last_forward = 0.0
            self._reset_forward()
        if (target, u92_target) != (self.target, self.u92_target):
            self.target, self.u92_target = target, u92_target
            self.propulsion_generation += 1

    def _apply_drive(self, forward, turn, power):
        total_pwm, budget_amps, trim, u92_trim, motors = self.drive_limits
        self.budget_amps = min(budget_amps, self.max_budget_amps)
        # One allocation module for every drive source (split: U92s drive, Minn Kotas turn).
        allocation = allocate(forward, turn, min(power, self.max_power), motors=motors,
                              max_total_pwm=min(total_pwm, self.max_total_pwm), budget_amps=self.budget_amps,
                              trim=trim, u92_trim=u92_trim)
        target, u92_target = allocation.minn_kota, allocation.u92
        self.last_forward = forward
        if forward <= 0.1 or sum(target) + sum(u92_target) <= 0:
            self._reset_forward()
        elif self.forward_since is None:
            self.forward_since = time.monotonic()
        self._set_targets(target, u92_target)

    def _reset_forward(self):
        self.forward_since = None
        self.forward_fix = None
        self.forward_fix_count = 0

    def _forward_course(self, fix, now, wall_time):
        """Confirm the course using distinct, fresh fixes from this forward command."""
        if self.forward_since is None:
            return None
        elapsed = now - self.forward_since
        if (fix is None or not fix.valid or not fix.position.valid
                or not finite(fix.capture) or not wall_time - MAX_FIX_AGE_S < fix.capture <= wall_time
                or fix.capture <= wall_time - elapsed
                or not finite(fix.speed_mps) or fix.speed_mps <= COURSE_MIN_SPEED_MPS
                or not finite(fix.course_deg) or not 0 <= fix.course_deg <= 360):
            self.forward_fix_count = 0
            return None
        epoch = fix.epoch if finite(fix.epoch) else fix.capture
        if self.forward_fix is None or epoch > self.forward_fix[0]:
            if self.forward_fix is not None and fix.capture - self.forward_fix[1] >= MAX_FIX_AGE_S:
                self.forward_fix_count = 0
            self.forward_fix = epoch, fix.capture
            self.forward_fix_count = min(2, self.forward_fix_count + 1)
        fix_age = wall_time - self.forward_fix[1]
        if (epoch == self.forward_fix[0] and fix_age < MAX_FIX_AGE_S and self.forward_fix_count >= 2
                and elapsed - fix_age >= FORWARD_CONFIRMATION_S):
            return epoch
        return None

    @property
    def _goto_active(self):
        return self.autopilot is not None and self.autopilot.ended is None

    def _tuning(self, sections=None):
        """Snapshot the server's tuning store at a run start. Call outside Pilot's lock.

        The run's worker thread prefetches live changes outside the lock, so a tick never reads files.
        """
        options = {"deferred": True} if sections is None else {"deferred": True, "sections": sections}
        if self.tuning_store is not None:
            return MissionTuning(self.tuning_store, **options)
        try:
            return MissionTuning(TuningStore(tuning_path()), **options)
        except (OSError, ValueError) as error:
            logging.warning("Using repository tuning (%s)", error)
            return MissionTuning(None)

    def _poll_goto_tuning(self, run):
        """Apply live Guidance fields; the allocation fields stay latched from the start."""
        if run.tuning is None or "guidance" not in run.tuning.poll():
            return
        try:
            run.guidance.gains = run.tuning.gains()
        except ValueError as error:
            logging.warning("Live guidance tuning rejected: %s", error)

    def _end_goto(self, reason, status="stopped"):
        if self._goto_active:
            self.autopilot.ended = time.monotonic()
            self.autopilot.status, self.autopilot.reason = status, reason
            self.propulsion_generation += 1
            self._set_targets((0, 0), (0, 0))
            self.poll_link.set()

    def goto_start(self, body, lease):
        target = Point(body.get("lat"), body.get("lon"))
        speed, radius = body.get("speed_limit", 0.3), body.get("arrival_radius_m", 2.0)
        if not target.valid:
            raise Rejected(400, "Set a valid latitude and longitude.")
        if not finite(speed) or not 0.1 <= speed <= 1.0:
            raise Rejected(400, "Speed limit must be between 10% and 100%.")
        if not finite(radius) or not 0.5 <= radius <= 20:
            raise Rejected(400, "Arrival radius must be between 0.5 m and 20 m.")
        try:
            polygon = read_geofence(self.geofence_path)
        except (OSError, ValueError, RecursionError) as error:
            raise Rejected(409, "Go-to-point geofence could not be read or is invalid.") from error
        tuning = self._tuning(("guidance",))
        try:
            gains = tuning.gains()
        except ValueError as error:
            raise Rejected(409, f"Guidance tuning is invalid: {error}") from error
        with self.lock:
            self._check_deadlines()
            if self.mode_request is not None:
                raise Rejected(409, "Wait for Pilot to finish changing mode.")
            if self.lease is None or self.lease != lease:
                raise Rejected(409, "Arm drive on the Pilot tab in this browser first.")
            if self._goto_active:
                raise Rejected(409, "Stop the current Go-to-point run first.")
            if self._mission_active or self._ros_active:
                raise Rejected(409, "Stop the current autonomous drive first.")
            if not self.firmware_armed or self.link_paused or not self.drive_neutral:
                raise Rejected(409, "Wait for an armed motor link and a neutral Pilot drive packet.")
            if not self.simulated and (self.simulation_only or body.get("confirm_real_time") is not True):
                raise Rejected(409, "Real time requires an explicit props-clear and kill-switch confirmation.")
            if reason := self._navigation_problem(target, polygon, time.time()):
                raise Rejected(409, reason)
            now = time.monotonic()
            self._cancel_compass()
            run = GoToRun(Guidance(target, speed, radius, gains=gains), secrets.token_urlsafe(18), now, None, now,
                          polygon, tuning=tuning)
            self.autopilot = run
            return {**self._goto_state(), "heartbeat_token": run.token}

    def _navigation_problem(self, target, polygon, wall_time):
        if reason := fix_problem(self.nav_fix, wall_time, require_recent_gst=not self.simulated):
            return reason
        position = self.nav_fix.position
        if distance_bearing(position, target)[0] > GOTO_MAX_RANGE:
            return "Target must be within 200 m of the boat."
        if polygon and not inside_polygon(target, polygon):
            return "Target is outside the Go-to-point geofence."
        if polygon and not inside_polygon(position, polygon):
            return "Boat is outside the Go-to-point geofence."
        return None

    def goto_heartbeat(self, token):
        with self.lock:
            self._check_deadlines()
            if (self.autopilot is None or not isinstance(token, str) or not token.isascii()
                    or not secrets.compare_digest(token, self.autopilot.token)):
                raise Rejected(409, "Go-to-point heartbeat belongs to a different run.")
            if self._goto_active:
                self.autopilot.heartbeat = time.monotonic()
            return self._goto_state()

    def goto_state(self):
        with self.lock:
            self._check_deadlines()
            return self._goto_state()

    def _goto_state(self):
        run = self.autopilot
        fix = self.nav_fix
        problem = fix_problem(fix, time.time(), require_recent_gst=not self.simulated)
        # Show the boat whenever the receiver has a position; the gates only block starting a run.
        position = fix.position if fix is not None and fix.valid and fix.position.valid else None
        target = run.guidance.target if run else None
        distance, bearing = distance_bearing(position, target) if position and target else (None, None)
        accuracy_source = None
        if position is not None and finite(fix.accuracy_m) and fix.accuracy_m >= 0:
            accuracy_source = "estimated" if fix.accuracy_estimated else "simulated" if self.simulated else "measured"
        return {
            "mode": "simulation" if self.simulated else "realtime",
            "armed": self.lease is not None, "active": self._goto_active,
            "status": run.status if run else "idle", "reason": run.reason if run else problem,
            "gps_problem": problem, "gps_accuracy_source": accuracy_source,
            "position": asdict(position) if position else None,
            "target": asdict(target) if target else None, "distance_m": distance, "bearing_deg": bearing,
            "heading_deg": run.heading if self._goto_active else self.sim_heading,
            "heading_source": run.heading_source if self._goto_active else "simulation" if self.sim_heading is not None else None,
            "commands": {"minn_kota": self.target if self._goto_active else (0, 0),
                         "u92": self.u92_target if self._goto_active else (0, 0)},
            "elapsed_s": (time.monotonic() if run.ended is None else run.ended) - run.started if run else 0,
            "arrival_radius_m": run.guidance.arrival_radius_m if run else 2.0,
        }

    @property
    def _mission_active(self):
        return self.local_mission is not None and self.local_mission.mission.active

    def _neutral_mission(self):
        self.propulsion_generation += 1
        self._set_targets((0, 0), (0, 0))
        self.poll_link.set()

    def _end_mission(self, reason, status="stopped", *, operator=False):
        if self._mission_active:
            self._neutral_mission()
            now = time.time()
            self.gyro_calibrator.moving(now)
            mission = self.local_mission.mission
            command = mission.stop(now, reason, status=status, operator=operator)
            mission.record_command(now, command, {"minn_kota": self.target, "u92": self.u92_target})

    def mission_start(self, body, lease):
        if set(body) - {"gps_free", "confirm_real_time"} or body.get("gps_free", True) is not True:
            raise Rejected(400, "Mission starts accept GPS-free mode and props-clear confirmation only.")
        try:
            course = load_mission_course(self.mission_course_path, self.mission_speed_path)
        except (OSError, ValueError, RecursionError) as error:
            raise Rejected(409, str(error)) from error
        tuning = self._tuning()
        with self.lock:
            self._check_deadlines()
            if self.mode_request is not None:
                raise Rejected(409, "Wait for Pilot to finish changing mode.")
            if self.lease is None or self.lease != lease:
                raise Rejected(409, "Arm drive on the Pilot tab in this browser first.")
            if self._mission_active or self._goto_active or self._ros_active:
                raise Rejected(409, "Stop the current autonomous drive first.")
            if not self.firmware_armed or self.link_paused or not self.drive_neutral or self.drive_limits is None:
                raise Rejected(409, "Wait for an armed motor link and a neutral Pilot drive packet.")
            if not self.simulated and (self.simulation_only or body.get("confirm_real_time") is not True):
                raise Rejected(409, "Real time requires an explicit props-clear and kill-switch confirmation.")
            if not self.simulated and (course.raw["verification"] != "practice_measured"
                                       or course.speed.calibration != "practice_measured"):
                raise Rejected(409, "Real time requires a measured practice course and thrust table.")
            run_id = "mission-" + secrets.token_hex(12)
            revision = os.environ.get("ROBOAT_RELEASE", "working-tree")
            self._cancel_compass()
            evidence = self.mission_evidence.append if self.mission_evidence_dir is not None else None
            now = time.monotonic()
            self.local_mission = MissionRun(Mission(course, run_id, revision, time.time(), simulated=self.simulated,
                                                   emit=evidence, tuning=tuning,
                                                   gyro_calibrator=self.gyro_calibrator),
                                            secrets.token_urlsafe(18), now, now,
                                            evidence_ready=evidence is None)
            return {**self._mission_state(), "heartbeat_token": self.local_mission.token}

    def mission_heartbeat(self, token):
        with self.lock:
            self._check_deadlines()
            run = self.local_mission
            if (run is None or not isinstance(token, str) or not token.isascii()
                    or not secrets.compare_digest(token, run.token)):
                raise Rejected(409, "Mission heartbeat belongs to a different run.")
            if self._mission_active:
                run.heartbeat = time.monotonic()
            return self._mission_state()

    def mission_state(self):
        with self.lock:
            self._check_deadlines()
            return self._mission_state()

    @property
    def drive_moving(self):
        """Any commanded or applied thrust: the hull may be turning, so the gyro is not quiet."""
        return any(self.target) or any(self.u92_target) or any(self.applied) or any(self.u92_applied)

    def _mission_state(self):
        run = self.local_mission
        state = run.mission.status_snapshot() if run else {"status": "idle", "active": False, "gps_free": True}
        return {**state, "mode": "simulation" if self.simulated else "realtime", "armed": self.lease is not None,
                "gyro_quiet_s": round(self.gyro_calibrator.quiet_s(time.time()), 1),
                "commands": {"minn_kota": self.target if self._mission_active else (0, 0),
                             "u92": self.u92_target if self._mission_active else (0, 0)},
                "evidence": f"{run.mission.run_id}.jsonl" if run and run.evidence_ready
                and self.mission_evidence_dir is not None else None}

    def mission_tick(self, run, records, chart, magnetometer, *, now):
        with self.lock:
            self._check_deadlines()
            if not self._mission_active or self.local_mission is not run or self.mode_request is not None:
                return
            run.last_tick = time.monotonic()
            mission = run.mission
            for sample in records:
                mission.ingest(sample, now)
            if magnetometer is not None:
                mission.ingest(magnetometer, now)
            if chart is not None and chart.kind == "boat_map":
                mission.ingest(chart, now)
            applied = tuple(max(-255, min(255, mk + u92)) for mk, u92 in zip(self.applied, self.u92_applied))
            if run.heartbeat is None or not run.evidence_ready:
                return
            command = mission.step(now)
            if not mission.active:
                self._neutral_mission()
                self.gyro_calibrator.moving(now)
            else:
                self._apply_drive((command.left + command.right) / 2, (command.left - command.right) / 2,
                                  self.mission_power)
            mission.record_command(now, command, {"minn_kota": self.target, "u92": self.u92_target})
            capture = self.motor_sample_seconds
            if capture is not None and mission.started <= capture <= now and capture != run.last_thrust_capture:
                run.last_thrust_capture = capture
                run.thrust_sequence += 1
                mission.ingest(thrust_record(mission.run_id, mission.revision, run.thrust_sequence, capture, applied,
                                             source="gazebo-mixer" if self.simulated else "pilot-mixer-feedback"),
                               now)

    @property
    def _ros_active(self):
        return self.ros_run is not None and self.ros_run.ended is None

    def _end_ros(self, reason, status="stopped"):
        if self._ros_active:
            self.ros_run.ended = time.monotonic()
            self.ros_run.status, self.ros_run.reason = status, reason
            self._neutral_mission()

    def ros_start(self, body, lease):
        if set(body) - {"confirm_real_time"}:
            raise Rejected(400, "ROS drive starts accept the props-clear confirmation only.")
        tuning = self._tuning(("guidance",))
        try:
            allocation = tuning.gains().allocation()
        except ValueError as error:
            raise Rejected(409, f"Guidance tuning is invalid: {error}") from error
        with self.lock:
            self._check_deadlines()
            if not self.ros_bridge_ready:
                raise Rejected(409, "The ROS 2 command bridge is not running.")
            if self.mode_request is not None:
                raise Rejected(409, "Wait for Pilot to finish changing mode.")
            if self.lease is None or self.lease != lease:
                raise Rejected(409, "Arm drive on the Pilot tab in this browser first.")
            if self._mission_active or self._goto_active or self._ros_active:
                raise Rejected(409, "Stop the current autonomous drive first.")
            if not self.firmware_armed or self.link_paused or not self.drive_neutral or self.drive_limits is None:
                raise Rejected(409, "Wait for an armed motor link and a neutral Pilot drive packet.")
            if not self.simulated and (self.simulation_only or body.get("confirm_real_time") is not True):
                raise Rejected(409, "Real time requires an explicit props-clear and kill-switch confirmation.")
            now = time.monotonic()
            self._cancel_compass()
            self.ros_run = RosRun(secrets.token_urlsafe(18), now, now, allocation=allocation)
            return {**self._ros_state(), "heartbeat_token": self.ros_run.token}

    def ros_heartbeat(self, token):
        with self.lock:
            self._check_deadlines()
            if (self.ros_run is None or not isinstance(token, str) or not token.isascii()
                    or not secrets.compare_digest(token, self.ros_run.token)):
                raise Rejected(409, "ROS drive heartbeat belongs to a different run.")
            if self._ros_active:
                self.ros_run.heartbeat = time.monotonic()
            return self._ros_state()

    def ros_state(self):
        with self.lock:
            self._check_deadlines()
            return self._ros_state()

    def _ros_state(self):
        run = self.ros_run
        return {
            "mode": "simulation" if self.simulated else "realtime", "armed": self.lease is not None,
            "bridge": self.ros_bridge_ready, "active": self._ros_active,
            "status": run.status if run else "idle", "reason": run.reason if run else None,
            "commands_received": run.commands if run else 0,
            "commands": {"minn_kota": self.target if self._ros_active else (0, 0),
                         "u92": self.u92_target if self._ros_active else (0, 0)},
            "elapsed_s": (time.monotonic() if run.ended is None else run.ended) - run.started if run else 0,
        }

    def ros_command(self, request):
        """Apply one /roboat/cmd_vel request only inside an active, heartbeated ROS drive run."""
        with self.lock:
            self._check_deadlines()
            run = self.ros_run
            if not self._ros_active or self.mode_request is not None:
                return False
            wall = time.time()
            if ros_bridge.admission_problem(request, wall, run.request) is not None:
                return False
            if problem := ros_bridge.request_problem(request, wall, run.request):
                # A fresh, in-sequence command from this run's publisher that is invalid (or not
                # finite) means neutral now, not after the 0.3 s command lapse.
                if run.request is not None:
                    run.request = request
                run.status, run.reason = "holding", problem
                self._neutral_mission()
                return False
            run.request, run.commands, run.last_command = request, run.commands + 1, time.monotonic()
            if run.heartbeat is None or self.link_paused or not self.firmware_armed or self.drive_limits is None:
                run.status, run.reason = "waiting", "Waiting for the browser heartbeat and an armed link."
                self._set_targets((0, 0), (0, 0))
                return False
            run.status, run.reason = "driving", None
            self._apply_drive(*ros_bridge.drive_axes(request, run.allocation), self.mission_power)
            return True

    def ros_pilot_state(self):
        with self.lock:
            self._check_deadlines()
            run = self.ros_run
            heartbeat_ok = (self._ros_active and run.heartbeat is not None
                            and time.monotonic() < run.heartbeat + GOTO_HEARTBEAT_TIMEOUT)
            capture = self.motor_sample_seconds
            return {"mode": "simulation" if self.simulated else "realtime",
                    "armed": self.lease is not None and self.firmware_armed, "lease_active": self.lease is not None,
                    "heartbeat_ok": heartbeat_ok, "stop_latched": self.stop_pending,
                    "drive_source": self._drive_source(), "reason": run.reason if run else None,
                    "applied_pwm": tuple(max(-255, min(255, mk + u92)) for mk, u92 in zip(self.applied, self.u92_applied))
                    if capture is not None else (0, 0),
                    "applied_capture_seconds": capture or 0.0}

    def load_compass(self, path):
        self.compass_path = path
        self.compass = compass.load(path)
        if self.compass is not None:
            self.compass_reason = None if self.compass.aligned else (
                "Calibrated. Drive straight above 0.8 m/s with a GPS fix to align it."
            )
        elif path.exists():
            self.compass_reason = compass.RECALIBRATE_REASON

    def compass_tick(self, sample, fix):
        """Collect calibration samples, learn GPS alignment and publish the compass heading."""
        with self.lock:
            if self._mission_active:
                return
            self._check_deadlines()
            now, monotonic = time.time(), time.monotonic()
            self.compass_heading = self.compass_capture = None
            session = self.compass_session
            if session is not None and monotonic - session["started"] >= COMPASS_CALIBRATION_SECONDS:
                self.compass_session = None
                try:
                    calibration = compass.fit(session["samples"], now, source=session.get("source"))
                except ValueError as error:
                    self.compass_reason = f"Calibration failed: {error}"
                    return
                self.compass = calibration
                self.last_alignment_fix = None
                self.compass_reason = "Calibrated. Drive straight above 0.8 m/s with a GPS fix to align it."
            else:
                calibration = self._compass_sample(sample, fix, now, monotonic, session)
        if calibration is not None:
            self._save_compass(calibration)

    def _compass_sample(self, sample, fix, now, monotonic, session):
        epoch = None if self.simulated else self._forward_course(fix, monotonic, now)
        if sample is None:
            if session is None and self.compass is not None:
                self.compass_reason = "No fresh ZED magnetometer data."
            return None
        source, capture, mag, accel, yaw = sample
        if not finite(capture) or not now - compass.MAX_HEADING_AGE_S <= capture <= now:
            return None
        self.compass_source = source
        if session is not None:
            if (session.setdefault("source", source) == source
                    and (not session["samples"] or capture > session["samples"][-1][0])):
                session["samples"].append((capture, mag, accel, yaw))
            return None
        calibration = self.compass
        if calibration is None:
            return None
        if source != calibration.source:
            self.compass_reason = "The calibrated ZED magnetometer is not reporting."
            return None
        save = False
        if (epoch is not None and (self.last_alignment_fix is None or epoch > self.last_alignment_fix)
                and fix_problem(fix, now, require_recent_gst=True) is None
                and fix.speed_mps > compass.ALIGN_MIN_SPEED_MPS
                and monotonic - self.forward_since >= now - capture
                and finite(yaw) and abs(yaw) < compass.ALIGN_MAX_YAW_DPS
                and calibration.align(mag, accel, fix.course_deg)):
            self.last_alignment_fix = epoch
            save = calibration.alignment_updates - self.compass_saved_updates >= 20
        self.compass_heading = calibration.heading(mag, accel)
        if self.compass_heading is not None:
            self.compass_capture = capture
        if calibration.aligned:
            self.compass_reason = None
        else:
            self.compass_reason = (f"Aligning with GPS course: {calibration.alignment_updates}/"
                                   f"{compass.ALIGN_REQUIRED} straight-line samples.")
        return calibration if save else None

    def _save_compass(self, calibration):
        # Filesystem waits must stay out of the serial command lock.
        with self.compass_file_lock:
            with self.lock:
                if self.compass_path is None or self.compass is not calibration:
                    return
                path, snapshot = self.compass_path, replace(calibration)
            try:
                compass.save(path, snapshot)
            except OSError as error:
                with self.lock:
                    if self.compass is calibration:
                        self.compass_reason = f"Could not save the magnetometer calibration: {error}"
            else:
                with self.lock:
                    if self.compass is calibration:
                        self.compass_saved_updates = snapshot.alignment_updates

    def _compass_idle(self):
        self._check_deadlines()
        servo_busy = (self.actuator.lease is not None
                      or (self.actuator.reset_pending and self.actuator.position is not None))
        if (self.lease is not None or self.firmware_armed or self.uno["firmware_armed"] is True
                or self.stop_pending or self.mode_request is not None or servo_busy):
            raise Rejected(409, "Disarm Pilot and stop Go to point before changing the magnetometer calibration.")

    def _cancel_compass(self):
        if self.compass_session is not None:
            self.compass_session = None
            self.compass_reason = "Calibration canceled. Disarm Pilot to calibrate again."

    def compass_start(self):
        with self.lock:
            self._compass_idle()
            self.compass_heading = self.compass_capture = None
            self.compass_session = {"started": time.monotonic(), "samples": []}
            self.compass_reason = (f"Calibrating: turn the boat slowly through at least one full circle "
                                   f"over {COMPASS_CALIBRATION_SECONDS:g} s.")
            return self._compass_state()

    def compass_clear(self):
        with self.compass_file_lock:
            with self.lock:
                self._compass_idle()
                self.compass = self.compass_session = self.compass_heading = self.compass_capture = None
                self.last_alignment_fix = None
                self.compass_saved_updates = 0
                self.compass_reason = "Not calibrated. Start a magnetometer calibration in Settings."
            if self.compass_path is not None:
                try:
                    Path(self.compass_path).unlink(missing_ok=True)
                except OSError as error:
                    raise Rejected(500, "Could not clear the magnetometer calibration.") from error
        return self.compass_state()

    def compass_state(self):
        with self.lock:
            return self._compass_state()

    def _compass_state(self):
        calibration, session = self.compass, self.compass_session
        return {
            "calibrated": calibration is not None, "aligned": bool(calibration and calibration.aligned),
            "heading_deg": None if self.compass_heading is None else round(self.compass_heading, 1),
            "source": self.compass_source, "reason": self.compass_reason,
            "calibrating": session is not None,
            "calibration_elapsed_s": None if session is None else round(time.monotonic() - session["started"], 1),
            "calibration_seconds": COMPASS_CALIBRATION_SECONDS,
            "samples": None if session is None else len(session["samples"]),
            "coverage_deg": None if calibration is None else calibration.coverage_deg,
            "alignment_updates": None if calibration is None else calibration.alignment_updates,
        }

    def goto_tick(self, *, simulated, fix=None, yaw=None, heading=None):
        """Real time passes the receiver fix. Simulation passes Gazebo's GPS fix and pose heading."""
        with self.lock:
            if simulated != self.simulated or self.mode_request is not None or self._mission_active:
                return
            self.nav_fix = fix
            if simulated:
                self.sim_heading = heading if fix is not None and finite(heading) else None
                self._record_sim_track(fix)
            self._check_deadlines()
            if not self._goto_active:
                return
            run = self.autopilot
            now, wall_time = time.monotonic(), time.time()
            if reason := self._navigation_problem(run.guidance.target, run.polygon, wall_time):
                self._end_goto(reason)
                return
            run.last_tick = now
            if run.heartbeat is None:
                return
            if simulated:
                run.heading, run.heading_source = self.sim_heading, "simulation"
            else:
                heading = self.compass_heading
                if (self.compass_capture is None
                        or not wall_time - compass.MAX_HEADING_AGE_S <= self.compass_capture <= wall_time):
                    heading = None
                run.heading, run.heading_source = run.estimator.update(
                    wall_time, self.nav_fix, yaw, heading,
                    forward_confirmed=self._forward_course(self.nav_fix, now, wall_time) is not None)
            self._poll_goto_tuning(run)
            command = run.guidance.step(now, self.nav_fix, run.heading, fix_time=wall_time)
            if command.status in ("stopped", "arrived"):
                self._end_goto(command.reason, command.status)
                return
            run.status, run.reason = command.status, command.reason
            self._apply_drive((command.left + command.right) / 2, (command.left - command.right) / 2, self.max_power)

    def sim_gps(self):
        with self.lock:
            if not self.simulated or not self.sim_track or self.mode_request is not None:
                return None, None
            point = self.sim_track[-1]
            record = {
                "source": "gazebo/gps", "revision": os.environ.get("ROBOAT_RELEASE", "working-tree"),
                "capture_seconds": point["timestamp"], "sequence": self.sim_sequence,
                "valid": True, "data": {
                    "fix": True, "provenance": "simulated", "latitude_deg": point["lat"], "longitude_deg": point["lon"],
                    "ground_speed_mps": point["speed"], "horizontal_accuracy_m": 0.1,
                    "heading_deg": point["heading"],
                },
            }
            return record, list(self.sim_track)

    def _record_sim_track(self, fix):
        if fix is None or not fix.valid or not fix.position.valid or self.sim_heading is None:
            return
        if self.sim_track and fix.capture - self.sim_track[-1]["timestamp"] < GOTO_PERIOD * 0.95:
            return
        self.sim_sequence += 1
        self.sim_track.append({**asdict(fix.position), "timestamp": fix.capture, "simulated": True,
                               "heading": self.sim_heading, "speed": fix.speed_mps})

    def stop(self):
        with self.lock:
            self._check_deadlines()
            self._disarm(operator=True)
            return self._status()

    def actuator_request(self, action, body):
        with self.lock:
            self._check_deadlines()
            now = time.monotonic()
            lease = body.get("lease")
            direct_move = action == "position" and (lease is None or self.actuator.one_click)
            keepalive = action == "heartbeat" and self.actuator.one_click
            timeout = BROWSER_TIMEOUT if not self.simulated or direct_move or keepalive else None
            timing = {"heartbeat_timeout_ms": None if timeout is None else round(timeout * 1000)}
            try:
                if self.stop_pending or self.mode_request is not None:
                    raise Rejected(409, "Wait for Pilot to finish stopping or changing mode.")
                if action == "arm":
                    self.actuator.arm(lease, now, timeout)
                    self._cancel_compass()
                    self.servo_generation += 1
                    return {**self.actuator.status(), **timing, "lease": self.actuator.lease}
                position = body.get("position") if action == "position" else None
                if action == "position" and position not in ("A", "B"):
                    raise Rejected(400, "Choose servo position A or B.")
                if position is not None and body.get("servo_epoch", self.servo_epoch) != self.servo_epoch:
                    raise Rejected(409, "Servo command predates a stop or mode change. Choose a position again.")
                if direct_move:
                    self.actuator.move(lease, now, timeout, position)
                    self._cancel_compass()
                else:
                    self.actuator.update(lease, now, timeout, position)
                if position is not None:
                    self.servo_generation += 1
                    self.poll_link.set()
                result = {**self.actuator.status(), **timing}
                if direct_move:
                    result["lease"] = self.actuator.lease
                return result
            except ActuatorRejected as error:
                raise Rejected(409, str(error)) from error

    def exchange_actuator(self, link, *, prioritize_stop=False):
        with self.lock:
            self._check_deadlines()
            if not link.supports_actuator:
                if self.actuator.position is not None:
                    if self.actuator.lease is not None:
                        self.servo_generation += 1
                    self.actuator.reset()
                    self.actuator.position = None
                return
            lease = self.actuator.lease
            generation = self.servo_generation
            command = self.actuator.command()
        with self.lock:
            self._check_deadlines()
            if self.mode_request is not None or (prioritize_stop and self.stop_pending):
                return
            if generation != self.servo_generation:
                generation = self.servo_generation
                command, lease = self.actuator.command(), self.actuator.lease
            read_reply = link.send_actuator(command)
        position = read_reply()
        with self.lock:
            self._check_deadlines()
            # A queued position may supersede R while its acknowledgement is in flight.
            if (self.mode_request is None and self.actuator.lease == lease
                    and (generation == self.servo_generation or command == "R")):
                self.actuator.acknowledge(command, position)

    def serial_target(self):
        with self.lock:
            self._check_deadlines()
            return self.lease, self.target

    def serial_feedback(self, lease, enabled, outputs, reason=None):
        with self.lock:
            self._check_deadlines()
            if self.mode_request is not None:
                return
            self.last_ack = time.monotonic()
            self.motor_sample_seconds = time.time()
            self.firmware_armed = enabled
            self.applied = outputs
            if lease is not None and not enabled and self.lease == lease:
                self._disarm(reason or "Motor controller disarmed.")

    def u92_feedback(self, available, outputs):
        with self.lock:
            if self.mode_request is not None:
                return
            self.u92_available = available
            self.u92_applied = outputs

    def uno_state(self, mode, reason):
        with self.lock:
            if self.mode_request is None:
                self.uno.update(mode=mode, reason=reason)

    def uno_feedback(self, mode, link, enabled, applied, u92_applied, *, warning=None):
        with self.lock:
            if self.mode_request is not None:
                return
            self.uno_last_ack = time.monotonic()
            self.uno.update(
                mode=mode, reason=None, last_reply_seconds=time.time(),
                firmware_armed=enabled, applied=applied, u92_applied=u92_applied,
                supports_actuator=link.supports_actuator, supports_u92=link.supports_u92,
            )
            # Monitor warnings latch across healthy replies and reconnects until a mode change.
            if warning is not None:
                self.uno["warning"] = warning

    def serial_lost(self, reason="Motor link disconnected."):
        with self.lock:
            self.u92_applied = (0, 0)
            self.u92_available = False
            self.last_ack = None
            self.motor_sample_seconds = None
            self.firmware_armed = False
            self.applied = (0, 0)
            self._disarm(reason)
            self.actuator.position = None


class ArduinoLink:
    """Send a frame immediately and return its reply reader for the unlocked wait."""

    def __init__(self, serial_module, port, *, timeout=SERIAL_TIMEOUT):
        self.port = serial_module.Serial(
            port, 115200, timeout=timeout, write_timeout=timeout
        )
        self.message_id = 0
        self.supports_actuator = False
        self.supports_u92 = False

    def exchange(self, mode, outputs=(0, 0)):
        return self.send_drive(mode, outputs)()

    def monitor_stop(self):
        # Report even an unsafe but well-formed reply to STOP.
        return self.send_drive(STOP, (0, 0), monitor=True)()

    def send_drive(self, mode, outputs, *, monitor=False):
        self.message_id = self.message_id % 999999 + 1
        frame = f"B1 {self.message_id} {mode} {outputs[0]} {outputs[1]}\n".encode("ascii")
        if self.port.write(frame) != len(frame):
            raise OSError("Incomplete Arduino write.")
        return partial(self._read_drive, self.message_id, mode, outputs, monitor=monitor)

    def _read_drive(self, expected_id, mode, outputs, *, monitor):
        match = REPLY.fullmatch(self.port.read_until(b"\n", size=48))
        if match is None:
            raise OSError("No valid Arduino reply.")
        message_id, enabled, left, right = map(int, match.groups()[:4])
        if (
            message_id != expected_id
            or not all(-255 <= pwm <= 255 for pwm in (left, right))
            or (not monitor and (
                (mode == STOP and enabled)
                or any(requested == 0 and actual != 0 for requested, actual in zip(outputs, (left, right)))
                or (not enabled and (left or right))
            ))
        ):
            raise OSError("Unexpected Arduino reply.")
        self.supports_actuator = match.group(5) is not None
        self.supports_u92 = match.group(6) is not None
        return bool(enabled), (left, right)

    def exchange_u92(self, outputs):
        return self.send_u92(outputs)()

    def send_u92(self, outputs):
        self.message_id = self.message_id % 999999 + 1
        frame = f"U1 {self.message_id} {outputs[0]} {outputs[1]}\n".encode("ascii")
        if self.port.write(frame) != len(frame):
            raise OSError("Incomplete U92 write.")
        return partial(self._read_u92, self.message_id)

    def _read_u92(self, expected_id):
        match = U92_REPLY.fullmatch(self.port.read_until(b"\n", size=32))
        if match is None:
            raise OSError("No valid U92 reply.")
        message_id, left, right = map(int, match.groups())
        if message_id != expected_id or not all(-255 <= pwm <= 255 for pwm in (left, right)):
            raise OSError("Unexpected U92 reply.")
        return left, right

    def exchange_actuator(self, command):
        return self.send_actuator(command)()

    def send_actuator(self, command):
        self.message_id = self.message_id % 999999 + 1
        frame = f"S1 {self.message_id} {command}\n".encode("ascii")
        if self.port.write(frame) != len(frame):
            raise OSError("Incomplete actuator write.")
        return partial(self._read_actuator, self.message_id, command)

    def _read_actuator(self, expected_id, command):
        match = ACTUATOR_REPLY.fullmatch(self.port.read_until(b"\n", size=32))
        if match is None:
            raise OSError("No valid actuator reply.")
        message_id, position, armed = match.groups()
        position = position.decode("ascii")
        # The firmware selects its STOP position; both versions must disarm.
        if (int(message_id) != expected_id
                or (command == "X" and armed != b"0")
                or (command == "R" and armed != b"1")
                or (command in ("A", "B") and (position != command or armed != b"0"))):
            raise OSError("Unexpected actuator reply.")
        return position

    def close(self):
        self.port.close()


class GazeboLink:
    """Simulation's motor link. Pilot's approved PWM goes only to Gazebo, never to serial.

    It acknowledges ARM and STOP like the Uno so the controls work with no simulator,
    but every applied output is zero unless Gazebo accepted the update in the session
    that was current at ARM. A dropped, restarted or newly connected Gazebo session
    reports disarmed, so Pilot ends the lease and a fresh ARM is needed to drive it.
    """

    supports_actuator = True
    supports_u92 = True
    # The drive exchange carries the U92 pair too, so Gazebo gets all four thrusters in one update.
    drive_includes_u92 = True

    def __init__(self, simulator):
        self.simulator = simulator
        self.enabled = False
        self.session = None
        self.minn = self.u92 = (0, 0)
        self.next_u92 = None
        self.disarm_reason = None
        self.position = ACTUATOR_REST_POSITION
        self.actuator_armed = False

    def _forward(self, link):
        """Publish the pair (neutral outside the armed session). Return True if Gazebo applies it."""
        if not link.online:
            return False
        armed_session = self.enabled and self.session is not None and self.session == link.session
        drive = DrivePwm.from_pairs(self.minn, self.u92) if armed_session else DrivePwm()
        delivered = self.simulator.publish(drive, link)
        return delivered and armed_session and not link.needs_neutral

    def exchange(self, mode, outputs=(0, 0)):
        # send_drive's U92 pair for this update; None keeps the last pair (DRIVE only).
        u92, self.next_u92 = self.next_u92, None
        link = self.simulator.link()
        current = link.session if link.online else None
        self.disarm_reason = None
        if mode != DRIVE:
            self.enabled = mode == ARM
            self.session = current if self.enabled else None
        elif self.enabled and current != self.session:
            self.disarm_reason = ("Gazebo disconnected. Arm again to drive." if current is None
                                  else "Gazebo session changed. Arm again to drive it.")
            self.enabled, self.session = False, None
        self.minn = outputs if self.enabled and mode == DRIVE else (0, 0)
        if mode != DRIVE or not self.enabled:
            self.u92 = (0, 0)
        elif u92 is not None:
            self.u92 = u92
        live = self._forward(link)
        return self.enabled, self.minn if live else (0, 0)

    def send_drive(self, mode, outputs, u92=None):
        """u92: publish this U92 pair with the Minn Kota pair in the same update."""
        self.next_u92 = u92
        return partial(self.exchange, mode, outputs)

    def close(self):
        self.enabled, self.session = False, None
        self.minn = self.u92 = (0, 0)
        self._forward(self.simulator.link())

    def exchange_u92(self, outputs):
        self.u92 = outputs if self.enabled else (0, 0)
        live = self._forward(self.simulator.link())
        return self.u92 if live else (0, 0)

    def send_u92(self, outputs):
        return partial(self.exchange_u92, outputs)

    def send_actuator(self, command):
        return partial(self.exchange_actuator, command)

    def exchange_actuator(self, command):
        if command == "X":
            self.position = ACTUATOR_REST_POSITION
            self.actuator_armed = False
        elif command == "R":
            self.actuator_armed = True
        elif command in ("A", "B"):
            if not self.actuator_armed:
                raise OSError("Simulation servo requires an arm command.")
            self.actuator_armed = False
            self.position = command
        return self.position


def send_stop(link):
    """Dispatch both known STOP frames before reading either acknowledgement."""
    try:
        read_drive = link.send_drive(STOP, (0, 0))
    except OSError:
        if link.supports_actuator:
            try:
                link.send_actuator("X")
            except OSError:
                pass
        raise
    read_servo = link.send_actuator("X") if link.supports_actuator else None

    def read_stop():
        enabled, applied = read_drive()
        if read_servo is not None:
            position = read_servo()
        else:
            # The first B1 acknowledgement advertises the capabilities of a new link.
            position = link.send_actuator("X")() if link.supports_actuator else None
        return enabled, applied, position

    return read_stop


class UnoMonitor:
    """Poll the Uno from the simulation loop with only neutral serial commands."""

    def __init__(self, control, serial_module, port):
        self.control = control
        self.serial_module = serial_module
        self.port = port
        self.link = None
        self.ready_at = 0.0
        self.retry_at = 0.0
        if not port:
            control.uno_state(None, "Uno not connected: no Arduino port configured.")
        elif serial_module is None:
            control.uno_state("monitor", "Uno not connected: pySerial is unavailable.")

    def poll(self, now):
        if not self.port or self.serial_module is None or now < self.retry_at:
            return
        if self.retry_at:
            # A failed close must be retried before another handle can be opened.
            if not self.close():
                self.retry_at = time.monotonic() + UNO_MONITOR_RETRY_SECONDS
                return
            self.retry_at = 0.0
        try:
            if self.link is None:
                self.link = ArduinoLink(self.serial_module, self.port, timeout=UNO_MONITOR_TIMEOUT)
                # A USB open may reset the Uno. Keep simulated physics ticking during boot.
                self.ready_at = time.monotonic() + UNO_RESET_SECONDS
                self.control.uno_state("monitor", "Uno not connected: waiting for the Arduino to boot.")
                return
            if now < self.ready_at:
                return
            if self.ready_at:
                self.link.port.reset_input_buffer()
                self.ready_at = 0.0

            enabled, applied = self.link.monitor_stop()
            if enabled or any(applied):
                warning = ("Uno reported armed after STOP in Simulation." if enabled else
                           "Uno reported non-neutral output after STOP in Simulation.")
                self.control.uno_feedback("monitor", self.link, enabled, applied, None, warning=warning)
                enabled, applied = self.link.monitor_stop()
            u92_applied = self.link.exchange_u92((0, 0)) if self.link.supports_u92 else None
            warning = None
            if enabled:
                warning = "Uno reported armed after STOP in Simulation."
            elif any(u92_applied or ()):
                warning = "Uno reported non-neutral U92 output in Simulation."
            self.control.uno_feedback("monitor", self.link, enabled, applied, u92_applied, warning=warning)
        except OSError as error:
            self.control.uno_state("monitor", f"Uno not connected: {error}")
            self.close()
            self.retry_at = time.monotonic() + UNO_MONITOR_RETRY_SECONDS

    def close(self):
        if self.link is None:
            return True
        try:
            self.link.monitor_stop()
        except OSError:
            pass
        try:
            self.link.close()
        except OSError as error:
            self.control.uno_state("monitor", f"Uno not connected: could not close port ({error})")
            return False
        self.link = None
        return True


def run_autopilot(control, done, gateway, imu_directory):
    """Keep sensor I/O and guidance scheduling independent of the Uno link."""
    while not done.is_set():
        started = time.monotonic()
        with control.lock:
            simulated = control.simulated
            gps_free_active = control._mission_active
            run = control.autopilot if control._goto_active else None
            preferred = run.estimator.yaw_source if run else None
            calibrating = control.compass_session is not None
            identity = (control.compass_session.get("source") if calibrating else
                        control.compass.source if control.compass is not None else None)
        if gps_free_active:
            done.wait(GOTO_PERIOD)
            continue
        if run is not None and run.tuning is not None:
            run.tuning.prefetch()  # Tuning file reads stay outside Pilot's lock.
        fix = yaw = heading = None
        if simulated:
            # Gazebo GPS and pose stand in for the receiver and heading, read outside Pilot's lock.
            fix, heading = control.simulator.navigation()
        else:
            fix = read_gps(gateway.navigation())
            if run is not None:
                yaw = read_yaw(imu_directory, time.time(), preferred)
        control.goto_tick(simulated=simulated, fix=fix, yaw=yaw, heading=heading)
        if not simulated or calibrating:
            control.compass_tick(read_imu_sample(imu_directory, time.time(), identity=identity), fix)
        done.wait(max(0, GOTO_PERIOD - (time.monotonic() - started)))


def run_link(control, done, serial_module, port, *, fallback_drive_port=None):
    last_error = None
    monitor = None
    while not done.is_set():
        if monitor is not None:
            if not monitor.close():
                done.wait(UNO_MONITOR_RETRY_SECONDS)
                continue
            monitor = None
        simulated = control.select_link_mode()
        link = None
        try:
            if simulated:
                # Simulation drives Gazebo only. The Uno, if present, sees only STOP and neutral frames.
                link = GazeboLink(control.simulator)
                monitor = UnoMonitor(control, serial_module, port if not control.simulation_only else None)
            else:
                drive_port = port or fallback_drive_port
                if serial_module is None or not drive_port:
                    raise OSError("Real time requires pySerial and a configured Arduino port.")
                control.uno_state("drive", "Uno not connected: waiting for the Arduino to boot.")
                link = ArduinoLink(serial_module, drive_port)
                if not control.wake_link.wait(UNO_RESET_SECONDS):
                    link.port.reset_input_buffer()

            hardware_lease = None
            enabled = False
            while not done.is_set() and not control.wake_link.is_set():
                started = time.monotonic()
                with control.lock:
                    if control.mode_request is not None:
                        break
                    control.poll_link.clear()
                    lease, target = control.serial_target()
                    stopping = control.stop_pending
                    if stopping or lease is None or (enabled and lease != hardware_lease):
                        mode, outputs = STOP, (0, 0)
                    elif lease != hardware_lease:
                        mode, outputs = ARM, (0, 0)
                    else:
                        mode, outputs = DRIVE, target
                    u92 = control.u92_target if mode == DRIVE else (0, 0)
                    generation = control.propulsion_generation
                    servo_generation = control.servo_generation
                    if stopping:
                        read_reply = send_stop(link)
                    elif getattr(link, "drive_includes_u92", False):
                        # Never publish this period's Minn Kota pair beside last period's U92 pair.
                        read_reply = link.send_drive(mode, outputs, u92 if not control.link_paused else (0, 0))
                    else:
                        read_reply = link.send_drive(mode, outputs)
                if stopping:
                    enabled, applied, position = read_reply()
                    with control.lock:
                        if servo_generation == control.servo_generation:
                            control.stop_pending = False
                            if position is not None:
                                control.actuator.acknowledge("X", position)
                else:
                    enabled, applied = read_reply()
                hardware_lease = lease if enabled else None
                control.serial_feedback(lease if mode != STOP else None, enabled, applied,
                                        reason=getattr(link, "disarm_reason", None))
                u92_applied = None
                with control.lock:
                    control._check_deadlines()
                    if control.stop_pending or control.mode_request is not None:
                        continue
                    if link.supports_u92:
                        if (not enabled or lease is None or lease != control.lease or control.link_paused
                                or generation != control.propulsion_generation):
                            u92 = (0, 0)
                        read_u92 = link.send_u92(u92)
                    else:
                        read_u92 = None
                if read_u92 is not None:
                    u92_applied = read_u92()
                    if any(requested == 0 and actual != 0 for requested, actual in zip(u92, u92_applied)):
                        raise OSError("U92 reported non-neutral output after a neutral command.")
                    control.u92_feedback(True, u92_applied)
                else:
                    control.u92_feedback(False, (0, 0))
                if not simulated:
                    control.uno_feedback("drive", link, enabled, applied, u92_applied)
                if not control.poll_link.is_set():
                    control.exchange_actuator(link, prioritize_stop=True)
                if (monitor is not None and not control.poll_link.is_set()
                        and not done.is_set() and not control.wake_link.is_set()):
                    monitor.poll(time.monotonic())
                if last_error is not None:
                    print("Arduino link restored. Arm again to drive.", flush=True)
                    last_error = None
                control.poll_link.wait(max(0.0, SERIAL_PERIOD - (time.monotonic() - started)))
        except OSError as error:
            if not simulated:
                control.uno_state("drive", f"Uno not connected: {error}")
            if str(error) != last_error:
                print(f"Arduino link unavailable ({error})", flush=True)
                last_error = str(error)
        finally:
            control.serial_lost()
            if link is not None:
                try:
                    send_stop(link)()
                except OSError:
                    pass
                while True:
                    try:
                        link.close()
                        break
                    except OSError as error:
                        control.uno_state("drive", f"Uno not connected: could not close port ({error})")
                        if done.wait(UNO_MONITOR_RETRY_SECONDS):
                            break
            if monitor is not None and monitor.close():
                monitor = None
        if not done.is_set():
            control.wake_link.wait(1)


class PilotHandler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(0.8)

    def log_message(self, *_args):
        pass

    def reply(self, status, data, content_type="application/json"):
        if not isinstance(data, bytes):
            data = json.dumps(data).encode("utf-8")
        try:
            self.send_response(status)
            self.send_header("Content-Type", content_type if content_type.startswith(("image/", "font/"))
                             else f"{content_type}; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header(
                "Content-Security-Policy",
                "default-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'",
            )
            self.end_headers()
            self.wfile.write(data)
        except OSError:
            # The pilot may have released a control and canceled this request.
            pass

    def do_GET(self):
        if self.path == "/api/gcs/mission/state":
            if self.gcs_host() is not None:
                self.reply(200, self.server.control.mission_state())
            return
        if self.path == "/api/gcs/compass":
            if self.gcs_host() is not None:
                self.reply(200, self.server.control.compass_state())
            return
        if self.path.startswith("/api/gcs/autopilot/"):
            if self.gcs_host() is not None:
                if self.path == "/api/gcs/autopilot/state":
                    self.reply(200, self.server.control.goto_state())
                else:
                    self.reply(404, {"error": "Unknown autopilot route."})
            return
        if self.path.startswith("/api/gcs/ros/"):
            if self.path != "/api/gcs/ros/state":
                self.reply(404, {"error": "Unknown ROS drive route."})
            elif self.gcs_host() is not None:
                self.reply(200, self.server.control.ros_state())
            return
        if self.path.startswith(("/api/gcs/", "/tiles/")):
            self.gcs_get()
            return
        path = self.path.partition("?")[0]
        stream = path.endswith(".mjpg")
        preview = self.server.visible_previews().get(path[:-5] + ".jpg" if stream else path)
        if path in ("/api/status", "/api/map") or path.startswith("/api/camera/"):
            if self.gcs_host() is None:
                return
        if self.path == "/api/status":
            status = self.server.control.status()
            https_port = getattr(self.server, "https_port", None)
            if https_port is not None:
                status["https_port"] = https_port
            previews = self.server.visible_previews()
            if previews:
                status["camera_previews"] = list(previews)
            self.reply(200, status)
        elif self.path == "/api/map":
            self.reply(200, read_map_snapshot(self.server.current_map_path(), time.time()))
        elif path == OAK_DEPTH_JSON:
            metadata = read_depth_metadata(self.server.oak_depth_path)
            if metadata is None:
                self.reply(503, {"error": "No recent OAK depth metadata."})
            else:
                self.reply(200, metadata)
        elif isinstance(preview, CameraPreview) and not preview.device_present():
            self.reply(404, {"error": "Camera device is missing."})
        elif preview is not None and stream:
            self.camera_stream(preview)
        elif preview is not None:
            frame = preview.jpeg()
            if frame is None:
                self.reply(503, {"error": "No recent camera frame."})
            else:
                self.reply(200, frame, "image/jpeg")
        elif path in ("/mobile", "/mobile/"):
            self.send_response(302)
            self.send_header("Location", "/#pilot")
            self.send_header("Content-Length", "0")
            self.end_headers()
        elif self.path in PAGES:
            filename, kind = PAGES[self.path]
            self.reply(200, (WEB / filename).read_bytes(), kind)
        else:
            self.reply(404, {"error": "Page not found."})

    def camera_stream(self, preview):
        with preview.stream_client() as client:
            if client is None:
                self.reply(503, {"error": "Camera stream client limit reached."})
                return
            frame = preview.wait_frame(0, 0)
            if frame is None:
                self.reply(503, {"error": "No recent camera frame."})
                return
            self.close_connection = True
            stop = self.server.camera_stream_stop
            try:
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.send_header("X-Accel-Buffering", "no")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                while not stop.is_set():
                    started = time.monotonic()
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(frame.jpeg)}\r\n\r\n".encode("ascii")
                    )
                    self.wfile.write(frame.jpeg)
                    self.wfile.write(b"\r\n")
                    preview.stream_sent(client)
                    sequence = frame.sequence
                    deadline = started + CAMERA_STREAM_TIMEOUT
                    interval = 1 / preview.preview_fps
                    if stop.wait(max(0, min(deadline, started + interval) - time.monotonic())):
                        return
                    while not stop.is_set():
                        remaining = deadline - time.monotonic()
                        if remaining <= 0:
                            return
                        frame = preview.wait_frame(sequence, min(remaining, 0.25))
                        if frame is not None:
                            break
            except OSError:
                return

    def do_POST(self):
        if self.path.startswith("/api/gcs/mission/"):
            self.autopilot_post(self.path.removeprefix("/api/gcs/mission/"), kind="mission")
            return
        if self.path.startswith("/api/gcs/ros/"):
            self.autopilot_post(self.path.removeprefix("/api/gcs/ros/"), kind="ros")
            return
        if self.path.startswith(TUNING_ROUTE + "/"):
            self.gcs_tuning(write=True)
            return
        if self.path.startswith("/api/gcs/compass/"):
            self.compass_post(self.path.removeprefix("/api/gcs/compass/"))
            return
        if self.path.startswith("/api/gcs/autopilot/"):
            self.autopilot_post(self.path.removeprefix("/api/gcs/autopilot/"))
            return
        if self.path == PREFETCH_ROUTE:
            self.gcs_prefetch(write=True)
            return
        if self.path.startswith("/api/gcs/"):
            self.gcs_lab("POST")
            return
        control = self.server.control
        actuator_routes = {
            "/api/actuator/arm": "arm",
            "/api/actuator/heartbeat": "heartbeat",
            "/api/actuator/position": "position",
        }
        if self.path not in ("/api/arm", "/api/drive", "/api/stop", "/api/mode", *actuator_routes):
            self.reply(404, {"error": "Page not found."})
            return
        password = self.headers.get("X-Pilot-Password", "")
        if not password.isascii() or not secrets.compare_digest(password, control.pilot_password):
            self.reply(401, {"error": "Check the pilot password."})
            return
        if not self.gcs_browser_write(stop=self.path == "/api/stop"):
            return
        try:
            if self.path == "/api/stop":
                result = control.stop()
            elif self.path == "/api/mode":
                result = control.change_mode(self.read_body().get("mode"))
            elif self.path == "/api/arm":
                result = control.arm()
            elif self.path in actuator_routes:
                action = actuator_routes[self.path]
                epoch = control.servo_epoch
                body = self.read_body()
                if action == "position":
                    # The browser sends its last observed epoch. Older clients are
                    # still guarded if STOP occurs while the request body is read.
                    body.setdefault("servo_epoch", epoch)
                result = control.actuator_request(action, body)
            else:
                result = control.drive(self.read_body())
        except Rejected as error:
            self.reply(error.status, {"error": error.message})
        else:
            self.reply(200, result)

    def do_PUT(self):
        if self.path not in ("/api/gcs/mounts", SENSOR_SETTINGS_ROUTE):
            self.reply(404, {"error": "Page not found."})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 16384 or self.headers.get_content_type() != "application/json":
                raise ValueError
            data = self.rfile.read(size)
            if len(data) != size:
                raise ValueError
        except (OSError, ValueError):
            self.reply(400, {"error": "Send a JSON request of at most 16384 bytes."})
            return
        password = self.headers.get("X-Pilot-Password", "")
        if not password.isascii() or not secrets.compare_digest(password, self.server.control.pilot_password):
            self.reply(401, {"error": "Check the pilot password."})
            return
        if not self.gcs_browser_write():
            return
        if self.path == SENSOR_SETTINGS_ROUTE:
            try:
                config = decode_sensor_settings(data)
            except ValueError as error:
                self.reply(400, {"error": str(error)})
            else:
                self.gcs_sensor_settings(config)
            return
        try:
            config = json.loads(data)
            if not isinstance(config, dict):
                raise ValueError
        except (ValueError, RecursionError):
            self.reply(400, {"error": "Send a valid JSON object."})
            return
        store = self.server.mounts
        if store is None:
            self.reply(503, {"error": "Sensor mount storage is unavailable."})
            return
        try:
            result = store.save(config)
        except ValueError as error:
            self.reply(400, {"error": str(error)})
        except MountConflict as error:
            self.reply(409, {"error": str(error)})
        except OSError:
            self.reply(500, {"error": "Could not save sensor positions."})
        else:
            self.reply(200, result)

    def compass_post(self, action):
        body, body_error = self.gcs_command_body(512, required=False)
        if action not in ("calibrate", "clear"):
            self.reply(404, {"error": "Unknown compass route."})
            return
        control = self.server.control
        password = self.headers.get("X-Pilot-Password", "")
        if not password.isascii() or not secrets.compare_digest(password, control.pilot_password):
            self.reply(401, {"error": "Check the pilot password."})
            return
        if not self.gcs_browser_write():
            return
        if body_error is not None:
            self.reply(body_error.status, {"error": body_error.message})
            return
        try:
            result = control.compass_start() if action == "calibrate" else control.compass_clear()
        except Rejected as error:
            self.reply(error.status, {"error": error.message})
        else:
            self.reply(200, result)

    def autopilot_post(self, action, *, kind="goto"):
        start = "goto" if kind == "goto" else "start"
        if action not in (start, "heartbeat", "stop"):
            self.reply(404, {"error": "Unknown autopilot route."})
            return
        if action != "stop":
            body, error = self.gcs_command_body(512, required=True)
        control = self.server.control
        password = self.headers.get("X-Pilot-Password", "")
        if not password.isascii() or not secrets.compare_digest(password, control.pilot_password):
            self.reply(401, {"error": "Check the pilot password."})
            return
        if not self.gcs_browser_write(stop=action == "stop"):
            return
        state, begin, heartbeat = {
            "goto": (control.goto_state, control.goto_start, control.goto_heartbeat),
            "mission": (control.mission_state, control.mission_start, control.mission_heartbeat),
            "ros": (control.ros_state, control.ros_start, control.ros_heartbeat),
        }[kind]
        if action == "stop":
            control.stop()
            self.reply(200, state())
            return
        if error is not None:
            self.reply(error.status, {"error": error.message})
            return
        try:
            if action == start:
                result = begin(body, self.headers.get("X-Pilot-Lease"))
            else:
                result = heartbeat(body.get("heartbeat_token"))
        except Rejected as error:
            self.reply(error.status, {"error": error.message})
        else:
            self.reply(200, result)

    def read_body(self, max_bytes=512):
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= max_bytes or self.headers.get_content_type() != "application/json":
                raise ValueError
            body = json.loads(self.rfile.read(size))
            if not isinstance(body, dict):
                raise ValueError
            return body
        except (ValueError, RecursionError, OSError) as error:
            raise Rejected(400, "Invalid command body.") from error

    def gcs_command_body(self, max_bytes, *, required=False):
        # Consume a bounded request before replying. Closing with unread bytes
        # can reset the connection before the browser receives the error.
        try:
            if self.headers.get("Transfer-Encoding") is not None:
                raise Rejected(400, "Invalid command body.")
            if not required and self.headers.get("Content-Length", "0") == "0":
                return {}, None
            return self.read_body(max_bytes=max_bytes), None
        except Rejected as error:
            return None, error

    def gcs_scheme(self):
        return "https" if self.server.tls is not None else "http"

    def gcs_host(self):
        """Require the listener address or a configured alias for public GCS data."""
        host = listener_host(self.headers, self.connection.getsockname(), self.gcs_scheme(),
                             self.server.host_aliases)
        if host is None:
            self.reply(403, {"error": "Open Ground Control at the Roboat address."})
        return host

    def gcs_browser_write(self, *, stop=False):
        """Check this listener's Host and the browser evidence for the write."""
        host = self.gcs_host()
        if host is None:
            return False
        if not same_origin_browser(self.headers, host, self.gcs_scheme(), stop=stop):
            self.reply(403, {"error": "Send this request from the Ground Control page."})
            return False
        return True

    def gcs_get(self):
        if self.path == TUNING_ROUTE or self.path.startswith(TUNING_ROUTE + "/"):
            self.gcs_tuning()
            return
        if self.path == SENSOR_SETTINGS_ROUTE:
            if self.gcs_host() is not None:
                self.gcs_sensor_settings()
            return
        if self.path == "/api/gcs/mounts":
            if self.gcs_host() is None:
                return
            store = self.server.mounts
            if store is None:
                self.reply(503, {"error": "Sensor mount storage is unavailable."})
                return
            try:
                result = store.load()
            except (OSError, ValueError):
                self.reply(500, {"error": "Could not load sensor positions."})
            else:
                self.reply(200, result)
            return
        gateway = getattr(self.server, "gcs", None)
        if self.path == "/api/gcs/cameras":
            if self.gcs_host() is not None:
                self.reply(200, {"cameras": self.server.camera_status()})
        elif self.path.startswith(SATELLITE_ROUTE) or self.path == SATELLITE_ROUTE.rstrip("/"):
            if self.gcs_host() is not None:
                key = parse_tile_path(self.path)
                cache = gateway.satellite if gateway else None
                tile = cache.get(*key) if cache is not None and key else None
                if tile is None:
                    self.reply(404, {"error": "Satellite tile is unavailable."})
                else:
                    self.reply(200, *tile)
        elif self.path == PREFETCH_ROUTE:
            self.gcs_prefetch()
        elif gateway is None:
            self.reply(503, {"error": "Ground Control services are unavailable."})
        elif self.path == "/api/gcs/health":
            self.reply(200, gateway.health())
        elif self.path == "/api/gcs/stream":
            host = self.gcs_host()
            if host is not None:
                gateway.stream(self, host)
        elif self.path == "/api/gcs/overview":
            if self.gcs_host() is not None:
                overview = gateway.overview()
                gps, track = self.server.control.sim_gps()
                if gps is not None:
                    overview.update(pilot_gps=gps, track=track)
                self.reply(200, {**overview, "zed_imus": zed_imu_status(self.server.current_imu_dir())})
        elif self.path.startswith("/tiles/"):
            data = gateway.tile(self.path)
            if data is None:
                self.reply(404, {"error": "Offline tile is unavailable."})
            else:
                self.reply(200, data, "image/png")
        else:
            self.gcs_lab("GET")

    def gcs_sensor_settings(self, config=None):
        store = self.server.sensor_settings
        if store is None:
            self.reply(503, {"error": "Sensor settings storage is unavailable."})
            return
        try:
            result = store.load() if config is None else store.save(config, apply=self.server.configure_zeds)
        except SettingsConflict as error:
            self.reply(409, {"error": str(error)})
        except (OSError, ValueError):
            self.reply(500, {"error": "Could not load or save sensor settings."})
        else:
            self.reply(200, {**result, "applied": self.server.applied_sensor_settings()})

    def gcs_tuning(self, *, write=False):
        path = self.path[len(TUNING_ROUTE):]
        section, slash, action = path.removeprefix("/").partition("/")
        if write:
            body = None
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if (not 0 < size <= TUNING_REQUEST_LIMIT or self.headers.get("Transfer-Encoding") is not None
                        or self.headers.get_content_type() != "application/json"):
                    raise ValueError("Send a bounded JSON tuning request.")
                payload = self.rfile.read(size)
                if len(payload) != size:
                    raise ValueError("Incomplete tuning request.")
                body = decode_tuning(payload)
            except (OSError, ValueError) as error:
                body_error = str(error)
            password = self.headers.get("X-Pilot-Password", "")
            if not password.isascii() or not secrets.compare_digest(password, self.server.control.pilot_password):
                self.reply(401, {"error": "Check the pilot password."})
                return
            if not self.gcs_browser_write():
                return
            if body is None:
                self.reply(400, {"error": body_error})
                return
        elif self.gcs_host() is None:
            return
        if (not section and (write or path) or slash and action != ("reset" if write else "defaults")):
            self.reply(404, {"error": "Unknown tuning route."})
            return
        store = self.server.tuning
        if store is None:
            self.reply(503, {"error": "Tuning storage is unavailable."})
            return
        try:
            if write:
                result = store.save(section, body, reset=action == "reset")
            elif not section:
                result = {"sections": store.sections()}
            else:
                result = store.defaults(section) if action == "defaults" else store.load(section)
        except UnknownSection:
            self.reply(404, {"error": "Unknown tuning section."})
        except TuningConflict as error:
            self.reply(409, {"error": str(error)})
        except ValueError as error:
            self.reply(400 if write else 500, {"error": str(error)})
        except OSError:
            self.reply(500, {"error": "Could not load or save tuning."})
        else:
            self.reply(200, result)

    def gcs_prefetch(self, *, write=False):
        if write:
            body, body_error = self.gcs_command_body(512)
        if not (self.gcs_browser_write() if write else self.gcs_host() is not None):
            return
        if write:
            password = self.headers.get("X-Pilot-Password", "")
            control = self.server.control
            if not password or not password.isascii() or not secrets.compare_digest(password, control.pilot_password):
                self.reply(401, {"error": "Check the pilot password."})
                return
        gateway = self.server.gcs
        cache = gateway.satellite if gateway else None
        if cache is None:
            self.reply(404, {"error": "Satellite tiles are disabled."})
            return
        if not write:
            self.reply(200, cache.prefetch_status())
            return
        if body_error is not None:
            self.reply(400, {"error": "Send a JSON object of at most 512 bytes."})
            return
        if "lat" not in body and "lon" not in body:
            position = gateway.latest_tile_position()
            if position is None:
                self.reply(409, {"error": "No GPS fix. Pan the map and save the map centre instead."})
                return
        else:
            position = body.get("lat"), body.get("lon")
        try:
            result = cache.start_prefetch(*position)
        except ValueError as error:
            self.reply(400, {"error": str(error)})
        else:
            if result.get("busy"):
                self.reply(409, {**result, "error": "A map download is already running."})
            else:
                self.reply(202, result)

    def gcs_lab(self, method):
        gateway = getattr(self.server, "gcs", None)
        route = lab_route(method, self.path)
        if route is None:
            self.reply(404, {"error": "Unknown experiment route."})
            return
        if gateway is None:
            self.reply(503, {"error": "Experiment recorder is unavailable."})
            return
        data = None
        if method == "POST":
            # Read the bounded body before checking the origin so a rejected browser still
            # receives the reply instead of a reset connection. Nothing is forwarded until
            # the checks below pass.
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 4096 or self.headers.get_content_type() != "application/json":
                    raise ValueError
                data = self.rfile.read(size)
                if len(data) != size:
                    raise ValueError
            except (OSError, ValueError):
                self.reply(400, {"error": "Send a JSON request of at most 4096 bytes."})
                return
        if route == "/api/runs/delete":
            # Deleting saved data needs the Pilot password, unlike starting or stopping a recording.
            password = self.headers.get("X-Pilot-Password", "")
            if not password.isascii() or not secrets.compare_digest(password, self.server.control.pilot_password):
                self.reply(401, {"error": "Check the pilot password."})
                return
        if not (self.gcs_browser_write() if method == "POST" else self.gcs_host() is not None):
            return
        code, payload, content_type = gateway.request(method, route, data)
        self.reply(code, payload, content_type)


def _read_camera_metadata(path, time_field):
    if path is None:
        return None
    try:
        info = path.stat()
        if not stat.S_ISREG(info.st_mode) or info.st_size > DEPTH_METADATA_LIMIT:
            return None
        with path.open("rb") as stream:
            payload = stream.read(DEPTH_METADATA_LIMIT + 1)
        if len(payload) > DEPTH_METADATA_LIMIT:
            return None
        record = json.loads(payload)
        if (not isinstance(record, dict) or type(record.get("schema_version")) is not int
                or record["schema_version"] != 1):
            return None
        timestamp = record.get(time_field)
        if type(timestamp) not in (float, int) or not 0 <= time.time() - timestamp <= 5:
            return None
        json.dumps(record, allow_nan=False)
        return record
    except (OSError, ValueError, OverflowError, RecursionError):
        return None


def _capture_metadata(record):
    fields = {}
    for key in ("capture_profile", "fallback_reason"):
        value = record.get(key)
        if isinstance(value, str) and len(value) <= 4096:
            fields[key] = value
    for key in ("capture_fps", "preview_fps", "preview_limit_fps"):
        fps = record.get(key)
        if type(fps) in (int, float) and 0 <= fps <= 120:
            fields[key] = fps
    return fields


def read_depth_metadata(path):
    record = _read_camera_metadata(path, "capture_seconds")
    if record is None:
        return None
    try:
        if (record.get("depth_units") != "meters" or record.get("time_source") != "host_receive"
                or type(record.get("rotate_180")) is not bool
                or any(type(record.get(key)) is not int or record[key] <= 0 for key in ("width", "height"))):
            return None
        fraction = record.get("valid_fraction")
        if type(fraction) not in (float, int) or not 0 <= fraction <= 1:
            return None
        distances = ("min_m", "median_m", "max_m", "center_depth_m")
        for key in distances:
            value = record[key]
            if value is not None and (type(value) not in (float, int) or not math.isfinite(value) or value <= 0):
                return None
        fields = ("schema_version", "capture_seconds", "time_source", "depth_units",
                  "width", "height", "rotate_180", "valid_fraction", *distances)
        return {**{key: record[key] for key in fields}, **_capture_metadata(record)}
    except (OSError, ValueError, KeyError, OverflowError, RecursionError):
        return None


class GazeboPreview(SharedJpegPreview):
    """A Gazebo camera JPEG from the file bridge, served only while Pilot is in Simulation."""

    def __init__(self, path, name, active, **options):
        super().__init__(path, name, **options)
        self._active = active
        self._status.provider = "gazebo"

    def _refresh(self):
        if not self._active():
            self._status.online = False
            self._status.last_error = "Gazebo images appear only in Simulation."
            return
        super()._refresh()


GAZEBO_PREVIEWS = {
    "zed_front": ("/api/camera/gazebo-zed-front.jpg", "Gazebo ZED front"),
    "zed_rear": ("/api/camera/gazebo-zed-rear.jpg", "Gazebo ZED rear"),
    "oak": ("/api/camera/gazebo-oak.jpg", "Gazebo OAK"),
    "gazebo_view": ("/api/camera/gazebo-view.jpg", "Gazebo view"),
}


def gazebo_previews(simulator, active, *, preview_fps=DEFAULT_PREVIEW_FPS):
    """Camera cards for Gazebo's ZED, OAK and third-person follow camera, live while active() is true."""
    if not simulator.enabled:
        return {}
    return {url: GazeboPreview(simulator.frames_dir / f"{camera}.jpg", name, active, preview_fps=preview_fps)
            for camera, (url, name) in GAZEBO_PREVIEWS.items()}


class PilotServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address, control, camera_previews, *, tls=None, https_port=None, map_path=None, gcs=None,
                 oak_depth_path=None, oak_color_status_path=None, mounts=None, host_aliases=(),
                 zed_imu_dir=None, sensor_settings=None, oak_imu_path=None, tuning=None):
        self.control = control
        self.camera_previews = camera_previews
        self.oak_depth_path = oak_depth_path
        self.oak_color_status_path = oak_color_status_path
        self.zed_imu_dir = zed_imu_dir
        self.oak_imu_path = oak_imu_path
        self.sensor_settings = sensor_settings
        self.tuning = tuning
        self.camera_stream_stop = threading.Event()
        self.tls = tls
        self.host_aliases = tuple(host_aliases)
        self.https_port = https_port
        self.map_path = map_path
        self.gcs = gcs
        self.mounts = mounts
        super().__init__(address, PilotHandler)

    def visible_previews(self):
        """Every configured preview, with Gazebo cameras only while Pilot is in Simulation."""
        simulated = self.control.simulated
        return {url: preview for url, preview in self.camera_previews.items()
                if simulated or not isinstance(preview, GazeboPreview)}

    def _simulator(self):
        simulator = self.control.simulator
        return simulator if self.control.simulated and simulator.enabled else None

    def current_map_path(self):
        """Simulation shows Gazebo's perception map; Real time shows the boat's."""
        if self.control.simulated:
            simulator = self._simulator()
            return simulator.map_path if simulator else None
        return self.map_path

    def current_imu_dir(self):
        simulator = self._simulator()
        return simulator.imu_dir if simulator else self.zed_imu_dir

    def camera_status(self):
        cameras = []
        for url, preview in self.visible_previews().items():
            status = {key: value for key, value in preview.status().items() if key in CAMERA_FIELDS}
            status.update(url=url, stream_url=url.removesuffix(".jpg") + ".mjpg",
                          stream_fps=preview.stream_fps())
            if status["provider"] == "opencv-v4l2":
                status["depth"] = {"available": False, "reason": ZED_DEPTH_REASON}
            elif url == OAK_DEPTH_JPEG:
                metadata = read_depth_metadata(self.oak_depth_path)
                status.update(kind="depth", capture_seconds=None, capture_fps=None,
                              timestamp_source=None, age_seconds=None)
                if metadata is not None:
                    status.update(metadata, timestamp_source=metadata["time_source"],
                                  age_seconds=round(time.time() - metadata["capture_seconds"], 3))
                else:
                    status.update(valid=False, stale=True)
            elif url == "/api/camera/oak.jpg":
                metadata = _read_camera_metadata(self.oak_color_status_path, "updated_seconds")
                # File changes measure the preview rate, independent of camera capture.
                status["capture_fps"] = None
                if metadata is not None:
                    status.update(_capture_metadata(metadata))
            cameras.append(status)
        return cameras

    def configure_zeds(self, settings):
        failure = None
        for key in ("zed1", "zed2"):
            preview = self.camera_previews.get(SETTINGS_CAMERAS[key])
            if preview is not None:
                try:
                    preview.configure(settings[key])
                except (OSError, ValueError) as error:
                    failure = failure or error
        if failure is not None:
            raise failure

    def applied_sensor_settings(self):
        applied = dict.fromkeys(sensor_defaults())
        cameras = {camera["url"]: camera for camera in self.camera_status()}
        for key, url in SETTINGS_CAMERAS.items():
            camera = cameras.get(url, {})
            if camera.get("valid") is True:
                applied[key] = {field: camera[field] for field in (
                    "capture_profile", "capture_fps", "preview_fps", "preview_limit_fps",
                    "usb_speed_mbps", "fallback_reason",
                ) if camera.get(field) is not None}

        oak_status = _read_camera_metadata(self.oak_color_status_path, "updated_seconds") or {}
        imu = _read_camera_metadata(self.oak_imu_path, "capture_seconds")
        if imu is not None and time.time() - imu["capture_seconds"] <= IMU_STALE_SECONDS:
            applied["oak_imu"] = {key: imu[key] for key in (
                "requested_rate_hz", "measured_rate_hz", "fallback_reason",
            ) if imu.get(key) is not None}
        for key, field in (("oak_color", "fallback_reason"), ("oak_depth", "depth_fallback_reason"),
                           ("oak_imu", "imu_fallback_reason")):
            reason = oak_status.get(field)
            if isinstance(reason, str):
                applied[key] = {"fallback_reason": reason, **(applied[key] or {})}

        zeds = [imu for imu in zed_imu_status(self.zed_imu_dir) if imu["valid"]]
        if zeds:
            applied["zed_imu"] = {"devices": [{key: imu[key] for key in (
                "name", "publish_hz", "measured_rate_hz",
            ) if key in imu} for imu in zeds]}

        lab = mapping(self.gcs.overview().get("lab")) if self.gcs is not None else {}
        gps = mapping(mapping(lab.get("latest")).get("gps"))
        capture = gps.get("capture_seconds")
        if not lab.get("simulated") and finite(capture) and 0 <= time.time() - capture <= 3:
            data = mapping(gps.get("data"))
            if data.get("status") in ("fix", "no_fix"):
                live = {"rate_hz": data.get("configured_rate_hz"),
                        "observed_rate_hz": data.get("observed_rate_hz", gps.get("rate_hz"))}
                applied["gps"] = {key: value for key, value in live.items() if finite(value)}
                if isinstance(data.get("rate_fallback_reason"), str):
                    applied["gps"]["fallback_reason"] = data["rate_fallback_reason"]
        return applied

    def shutdown(self):
        self.camera_stream_stop.set()
        super().shutdown()

    def server_close(self):
        self.camera_stream_stop.set()
        super().server_close()

    def process_request_thread(self, request, client_address):
        if self.tls is not None:
            request.settimeout(2)
            try:
                request = self.tls.wrap_socket(request, server_side=True)
            except OSError:
                request.close()
                return
        super().process_request_thread(request, client_address)


TAILNET = IPv4Network("100.64.0.0/10")


def tailnet_address(text):
    """Return a Tailscale (CGNAT) IPv4 host address, or raise ValueError."""
    address = IPv4Address(text)
    if address not in TAILNET:
        raise ValueError(f"{text} is not a Tailscale address in {TAILNET}")
    return address


def serve_hotspot(address, control, camera_previews, done, **options):
    last_error = None
    while not done.is_set():
        try:
            with PilotServer(address, control, camera_previews, **options) as server:
                server.timeout = 0.25
                scheme = "https" if options.get("tls") is not None else "http"
                print(f"Hotspot pilot page  {scheme}://{address[0]}:{address[1]}", flush=True)
                while not done.is_set():
                    server.handle_request()
                return
        except OSError as error:
            # The Jetson hotspot may come up after the pilot service at boot.
            if str(error) != last_error:
                print(f"Waiting for hotspot address {address[0]} ({error})", flush=True)
                last_error = str(error)
            done.wait(1)


def main():
    state_directory = os.environ.get("STATE_DIRECTORY")
    mounts_path = Path(state_directory) / "sensor-mounts.json" if state_directory else DEFAULT_ACTIVE_PATH
    cache_directory = os.environ.get("CACHE_DIRECTORY")
    tile_cache_path = (Path(cache_directory) if cache_directory else Path.home() / "roboat-gcs") / "tiles" / "sat"

    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--serial", metavar="PORT", help="Arduino USB device, e.g. COM5")
    mode.add_argument("--simulate", action="store_true", help="start in Simulation without live drive")
    mode.add_argument("--list-ports", action="store_true", help="list all USB serial ports")
    parser.add_argument("--live-port", metavar="PORT", default=os.environ.get("ROBOAT_LIVE_PORT"),
                        help="Arduino port monitored in Simulation and used for drive in Real time")
    parser.add_argument(
        "--camera", action="append", default=[], metavar="DEVICE",
        help="ZED video device for preview, e.g. /dev/video0 (repeat for multiple cameras)",
    )
    parser.add_argument("--camera-capture-fps", type=frame_rate, help="optional upper bound for ZED capture")
    parser.add_argument("--zed-profile", choices=ZED_PROFILES, default="auto",
                        help="ZED resolution family to try (default: auto)")
    parser.add_argument("--camera-preview-fps", type=preview_rate, default=DEFAULT_PREVIEW_FPS,
                        help="maximum ZED and shared RGB preview rate (default 30, capped at 30)")
    parser.add_argument("--zed-frame-dir", type=Path, default=os.environ.get("ROBOAT_ZED_FRAME_DIR") or None,
                        metavar="DIR",
                        help="also publish full ZED frames for perception as DIR/<mount id>.rbf "
                             "(also ROBOAT_ZED_FRAME_DIR)")
    parser.add_argument("--zed-export-fps", type=export_rate, default=DEFAULT_EXPORT_FPS, metavar="FPS",
                        help="ZED frame export rate cap, 1 to 120; 0 (default) exports every captured frame")
    parser.add_argument("--zed-export-encoding", choices=EXPORT_ENCODINGS, default=DEFAULT_EXPORT_ENCODING,
                        help="raw (default) writes BGR pixels with no encode or decode; jpeg is smaller")
    parser.add_argument("--bind", default="127.0.0.1", help="local Wi-Fi IPv4 address")
    parser.add_argument("--hotspot-bind", default=os.environ.get("ROBOAT_HOTSPOT_BIND"),
                        metavar="IP", help="also listen on this specific private hotspot address")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--gcs-lab-port", type=int, default=8084, help="independent loopback experiment recorder port")
    parser.add_argument("--mounts", type=Path, default=os.environ.get("ROBOAT_MOUNTS", mounts_path),
                        help="active sensor mounting configuration JSON file (also ROBOAT_MOUNTS)")
    parser.add_argument("--sensor-settings", type=Path, default=sensor_settings_path(),
                        help="active camera and sampling settings JSON file")
    parser.add_argument("--tuning", type=Path, default=tuning_path(), help="shared Ground Control tuning file")
    parser.add_argument("--offline-tiles", type=Path, help="local z/x/y.png tile directory")
    parser.add_argument("--tile-cache", type=Path, default=os.environ.get("ROBOAT_TILE_CACHE", tile_cache_path),
                        help="satellite tile cache directory (also ROBOAT_TILE_CACHE)")
    parser.add_argument("--tile-url", default=DEFAULT_URL, help="HTTP(S) tile URL with {z}, {x}, and {y}")
    parser.add_argument("--no-satellite", action="store_true", help="disable satellite tile downloads")
    parser.add_argument("--simulation-only", action="store_true", help="prevent switching a preview to live hardware")
    parser.add_argument("--gazebo", default=os.environ.get("ROBOAT_GAZEBO_HOST") or "auto", metavar="auto|off|HOST",
                        help="Simulation vessel: auto reads the local Gazebo bridge, HOST adds a remote Gazebo ROS "
                             "peer, off leaves Simulation with no simulator (also ROBOAT_GAZEBO_HOST)")
    # Read at startup so an empty ROBOAT_GAZEBO_OUTPUT (the Jetson default) keeps the bridge default.
    parser.add_argument("--gazebo-output-dir", type=Path, default=os.environ.get("ROBOAT_GAZEBO_OUTPUT") or None,
                        metavar="DIR",
                        help="Gazebo file bridge output (default ROBOAT_GAZEBO_OUTPUT or the system temp roboat-gazebo)")
    parser.add_argument("--ros-bridge", choices=("auto", "on", "off"),
                        default=os.environ.get("ROBOAT_ROS_BRIDGE") or "auto",
                        help="accept ROS 2 /roboat/cmd_vel as an operator-started drive source when rclpy "
                             "and roboat_msgs import (also ROBOAT_ROS_BRIDGE)")
    parser.add_argument("--oak-preview", type=Path, help="latest JPEG from the shared OAK camera provider")
    parser.add_argument("--oak-depth-dir", type=Path, help="directory containing the OAK depth JPEG and JSON")
    parser.add_argument("--zed-imu-dir", type=Path, help="directory containing the ZED HID IMU JSON snapshots")
    parser.add_argument("--mission-course", type=Path, default=MISSION_CONFIG / "autonomy-course.json")
    parser.add_argument("--mission-speed-table", type=Path, default=MISSION_CONFIG / "autonomy-speed.json")
    parser.add_argument("--mission-evidence-dir", type=Path, help="defaults to mission-evidence under Pilot state")
    parser.add_argument("--oak-ip", default=os.environ.get("ROBOAT_OAK_IPV4"),
                        help="configured OAK IPv4 address shown in Sensors")
    parser.add_argument("--hotspot-tls-pem", type=Path, default=os.environ.get("ROBOAT_HOTSPOT_TLS_PEM"),
                        help="PEM containing the HTTPS certificate and private key")
    parser.add_argument("--hotspot-https-port", type=int, default=8443)
    parser.add_argument("--host-alias", action="append", default=[], metavar="NAME",
                        help="allowed DNS name for Ground Control (repeatable, also ROBOAT_HOST_ALIASES)")
    parser.add_argument("--tailnet-bind", default=os.environ.get("ROBOAT_TAILNET_BIND"), metavar="IP",
                        help="also serve the HTTPS pilot on this Jetson Tailscale address, same password checks")
    parser.add_argument("--hotspot-https-only", action="store_true",
                        help="serve the hotspot pilot only over HTTPS and keep loopback HTTP")
    parser.add_argument("--map-observations", type=Path, default=os.environ.get("ROBOAT_MAP_OBSERVATIONS"),
                        metavar="FILE", help="latest boat-relative detection snapshot in JSONL format")
    parser.add_argument(
        "--pilot-password-file", type=Path,
        metavar="FILE", help="read a persistent pilot password from a private file",
    )
    parser.add_argument("--max-power", type=int, default=100, metavar="PERCENT")
    parser.add_argument(
        "--max-total-pwm", type=int, metavar="SUM_PERCENT",
        help="combined absolute PWM percentage ceiling, 0 to 200, default twice --max-power",
    )
    parser.add_argument(
        "--budget-amps", type=float, default=MAX_BUDGET_AMPS, metavar="AMPS",
        help="combined estimated current budget, 0 to 60 A; 60 permits full PWM on both motors",
    )
    args = parser.parse_args()
    aliases = os.environ.get("ROBOAT_HOST_ALIASES", "").strip()
    if aliases:
        args.host_alias.extend(name.strip() for name in aliases.split(","))
    try:
        host_aliases = tuple(host_alias(name) for name in args.host_alias)
        tile_url_host(args.tile_url)
    except ValueError as error:
        parser.error(str(error))
    if not 1 <= args.max_power <= 100:
        parser.error("--max-power must be between 1 and 100")
    if args.max_total_pwm is not None and not 0 <= args.max_total_pwm <= 200:
        parser.error("--max-total-pwm must be between 0 and 200")
    if not 0 <= args.budget_amps <= MAX_BUDGET_AMPS:
        parser.error("--budget-amps must be between 0 and 60")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if not 1 <= args.gcs_lab_port <= 65535 or args.gcs_lab_port == args.port:
        parser.error("choose a separate valid loopback recorder port")
    if args.simulation_only and (not args.simulate or args.serial or args.live_port
                                 or args.camera or args.oak_preview or args.oak_depth_dir):
        parser.error("--simulation-only needs --simulate and cannot configure hardware sources")
    if args.ros_bridge not in ("auto", "on", "off"):
        parser.error("--ros-bridge must be auto, on or off")
    try:
        simulator = GazeboVessel(args.gazebo, args.gazebo_output_dir)
    except ValueError as error:
        parser.error(str(error))
    if args.oak_ip is not None:
        from roboat.sensors.oak_preview import parse_camera_ip
        if args.oak_preview is None:
            parser.error("--oak-ip requires --oak-preview")
        try:
            args.oak_ip = parse_camera_ip(args.oak_ip)
        except ValueError as error:
            parser.error(str(error))
    if args.hotspot_bind:
        try:
            hotspot = IPv4Address(args.hotspot_bind)
        except ValueError:
            parser.error("--hotspot-bind must be a private IPv4 address assigned to the Jetson")
        if not hotspot.is_private or hotspot.is_loopback or hotspot.is_unspecified:
            parser.error("--hotspot-bind must be a private IPv4 address assigned to the Jetson")
    if args.hotspot_https_only and (not args.hotspot_tls_pem or args.bind != "127.0.0.1"):
        parser.error("--hotspot-https-only requires a TLS certificate and a 127.0.0.1 HTTP bind")
    if args.tailnet_bind:
        try:
            tailnet_address(args.tailnet_bind)
        except ValueError as error:
            parser.error(f"--tailnet-bind: {error}")
        if not args.hotspot_tls_pem:
            parser.error("--tailnet-bind requires the HTTPS certificate (--hotspot-tls-pem)")

    serial_module = None
    try:
        import serial as serial_module
        from serial.tools import list_ports
    except ImportError:
        serial_module = None
        if not args.simulate:
            parser.error("install pySerial with: python -m pip install -r requirements.txt")
    if args.list_ports:
        ports = sorted(list_ports.comports())
        for port in ports:
            print(f"{port.device}  {port.description}")
        if not ports:
            print("No serial ports found.")
        return
    tls = None
    if args.hotspot_tls_pem:
        if not args.hotspot_bind or not 1 <= args.hotspot_https_port <= 65535 or args.hotspot_https_port == args.port:
            parser.error("hotspot TLS requires --hotspot-bind and a distinct HTTPS port")
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.minimum_version = ssl.TLSVersion.TLSv1_2
        try:
            tls.load_cert_chain(args.hotspot_tls_pem)
        except OSError as error:
            parser.error(f"could not load hotspot TLS certificate and key: {error}")
    live_port = args.serial or args.live_port
    fallback_drive_port = "/dev/ttyACM0" if not args.simulation_only and sys.platform.startswith("linux") else None

    if args.camera:
        try:
            import cv2
        except ImportError:
            parser.error("--camera requires OpenCV with V4L2 support")

    password_override = os.environ.get("ROBOAT_PILOT_PASSWORD_FILE")
    password_file = Path(password_override) if password_override else args.pilot_password_file
    if password_file is None:
        parser.error("set --pilot-password-file or ROBOAT_PILOT_PASSWORD_FILE")
    try:
        pilot_password = password_file.read_text(encoding="ascii").rstrip("\r\n")
    except (OSError, UnicodeError):
        parser.error("could not read the configured pilot password file")
    if not 1 <= len(pilot_password) <= 128 or any(not "!" <= c <= "~" for c in pilot_password):
        parser.error("the pilot password must contain 1 to 128 printable ASCII characters without spaces")

    control = Control(
        args.max_power, args.simulate, args.max_total_pwm, args.budget_amps,
        pilot_password=pilot_password, simulation_only=args.simulation_only, simulator=simulator,
    )
    control.geofence_path = mounts_path.parent / "autopilot-geofence.json"
    control.mission_course_path = args.mission_course
    control.mission_speed_path = args.mission_speed_table
    control.mission_evidence_dir = args.mission_evidence_dir or mounts_path.parent / "mission-evidence"
    # One store for the Settings routes, missions and Go to point, so --tuning reaches all three.
    control.tuning_store = TuningStore(args.tuning)
    control.load_compass(mounts_path.parent / "compass-calibration.json")
    done = threading.Event()
    sensor_settings = SensorSettingsStore(args.sensor_settings)
    try:
        starting_settings = sensor_settings.load()["settings"]
    except (OSError, ValueError) as error:
        logging.getLogger(__name__).warning("Using default sensor settings (%s)", error)
        starting_settings = sensor_defaults()

    def frame_export(index):
        if args.zed_frame_dir is None or index not in ZED_CAMERA_IDS:
            return {}
        camera_id = ZED_CAMERA_IDS[index]
        return {"frame_export": args.zed_frame_dir / f"{camera_id}.rbf", "camera_id": camera_id,
                "export_fps": args.zed_export_fps, "export_encoding": args.zed_export_encoding}

    camera_previews = {
        f"/api/camera/{index}.jpg": CameraPreview(
            cv2, device, done, name=ZED_NAMES[index], preview_fps=args.camera_preview_fps,
            capture_fps=args.camera_capture_fps, zed_profile=args.zed_profile,
            settings=starting_settings.get(f"zed{index}"), **frame_export(index),
        )
        for index, device in enumerate(args.camera, start=1)
    }
    if args.oak_preview is not None:
        camera_previews["/api/camera/oak.jpg"] = SharedJpegPreview(
            args.oak_preview, "OAK-D Pro W", network_address=args.oak_ip, preview_fps=args.camera_preview_fps,
        )
    depth_path = None
    if args.oak_depth_dir is not None:
        depth_path = args.oak_depth_dir / "oak-depth.json"
        camera_previews[OAK_DEPTH_JPEG] = SharedJpegPreview(
            args.oak_depth_dir / "oak-depth.jpg", "OAK-D Pro W depth",
            preview_fps=args.camera_preview_fps,
        )
    camera_previews.update(gazebo_previews(simulator, lambda: control.simulated, preview_fps=args.camera_preview_fps))
    satellite = None if args.no_satellite else TileCache(args.tile_cache, args.tile_url)
    gateway = GcsGateway(args.gcs_lab_port, done, args.offline_tiles, satellite=satellite)
    threading.Thread(target=gateway.watch, daemon=True, name="GCS recorder health").start()
    mounts = MountStore(args.mounts, REPO_DEFAULT)
    zed_imu_dir = args.zed_imu_dir
    if zed_imu_dir is None and not args.simulation_only:
        zed_imu_dir = Path.home() / "roboat-gcs" / "hardware"
    options = {"map_path": args.map_observations, "gcs": gateway, "oak_depth_path": depth_path, "mounts": mounts,
               "host_aliases": host_aliases, "zed_imu_dir": zed_imu_dir,
               "sensor_settings": sensor_settings, "tuning": control.tuning_store}
    if args.oak_preview is not None:
        options["oak_color_status_path"] = args.oak_preview.with_suffix(".json")
        options["oak_imu_path"] = args.oak_preview.with_name("oak-imu.json")
    with PilotServer((args.bind, args.port), control, camera_previews, **options) as server:
        pilot_url = f"http://{args.bind}:{args.port}"
        print(f"Pilot page  {pilot_url}", flush=True)
        if (args.hotspot_bind and not args.hotspot_https_only
                and args.bind not in ("0.0.0.0", args.hotspot_bind)):
            threading.Thread(
                target=serve_hotspot,
                args=((args.hotspot_bind, args.port), control, camera_previews, done),
                kwargs={"https_port": args.hotspot_https_port if tls else None, **options},
                daemon=True,
            ).start()
        if tls is not None:
            # The Tailscale listener reuses the hotspot handler, so Host checks and the
            # pilot password apply unchanged; it waits for the address like the hotspot.
            for address in filter(None, (args.hotspot_bind, args.tailnet_bind)):
                threading.Thread(
                    target=serve_hotspot,
                    args=((address, args.hotspot_https_port), control, camera_previews, done),
                    kwargs={"tls": tls, **options},
                    daemon=True,
                ).start()
        worker = threading.Thread(
            target=run_link, args=(control, done, serial_module, live_port),
            kwargs={"fallback_drive_port": fallback_drive_port}, daemon=True,
        )
        autopilot_worker = threading.Thread(
            target=run_autopilot, args=(control, done, gateway, zed_imu_dir), daemon=True, name="Pilot Go to point",
        )
        mission_worker = threading.Thread(
            target=run_local_mission, args=(control, done, zed_imu_dir, args.map_observations),
            daemon=True, name="Pilot local mission",
        )

        def terminate(_signum, _frame):
            raise KeyboardInterrupt

        previous_sigterm = signal.getsignal(signal.SIGTERM)
        ros_worker = None
        try:
            signal.signal(signal.SIGTERM, terminate)
            worker.start()
            autopilot_worker.start()
            mission_worker.start()
            ros_worker = ros_bridge.start(control, done, args.ros_bridge,
                                          revision=os.environ.get("ROBOAT_RELEASE", "working-tree"))
            server.serve_forever(poll_interval=0.1)
        except KeyboardInterrupt:
            pass
        finally:
            control.stop()
            done.set()
            control.wake_link.set()
            control.poll_link.set()
            if satellite is not None:
                satellite.stop()
            if worker.ident is not None:
                worker.join(timeout=1)
            if autopilot_worker.ident is not None:
                autopilot_worker.join(timeout=1)
            if mission_worker.ident is not None:
                mission_worker.join(timeout=1)
            # Exiting while the bridge thread is still inside rclpy aborts the process (status 134).
            if ros_worker is not None:
                ros_worker.join(timeout=2)
            signal.signal(signal.SIGTERM, previous_sigterm)


if __name__ == "__main__":
    main()
