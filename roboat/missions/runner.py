"""Ordered, GPS-free course execution. Only Pilot or an offline caller applies commands.

The mission is a finite state machine advanced by a fixed-rate caller through
step(now). The tick never sleeps or blocks on I/O (tuning is a rate-limited
file stat). Every state is bounded: tasks by timeout_s, search by
search_timeout_s, holds by input_hold_timeout_s and the whole run by
mission_timeout_s. Guidance requests a body velocity, and the allocation model
turns it into the left/right fractions Pilot mixes.
"""

from dataclasses import replace
import logging
import math

from roboat.autonomy.goto import Command, Guidance, finite
from roboat.core.records import Record, record_reference
from roboat.localization.course_memory import CourseMemory
from roboat.localization.ekf import EkfConfig
from roboat.localization.gyro_calibration import GyroCalibration
from roboat.localization.local_state import EstimatorLimits, LocalState, vector
from roboat.missions.behaviors import Demand, Gate, Return, Search, Slalom, distance, project, shift
from roboat.missions.mission_config import TASK_NUMBERS, validate_raw
from roboat.missions.tuning import MissionTuning, apply_course_overrides


LOG = logging.getLogger(__name__)
LOG_INTERVAL_S = 5.0
ENVIRONMENT = "environment"
# Safety limits a live Settings save may only tighten (lower). Looser values wait for the next mission.
TIGHTEN_ONLY = ("estimator_hold_position_sigma_m", "estimator_hold_heading_sigma_rad", "estimator_slow_thrust")


def thrust_record(run_id, revision, sequence, now, pair, *, source):
    return Record(run_id, source, sequence, now, revision, "pilot_thrust", True,
                  {"forward_fraction": sum(pair) / 510.0, "applied_pwm": pair})


class Mission:
    def __init__(self, course, run_id, revision, started, *, simulated, emit=None, tuning=ENVIRONMENT,
                 gyro_calibrator=None):
        """tuning: ENVIRONMENT reads Ground Control's tuning file, None uses repository defaults.

        gyro_calibrator: the GyroCalibrator fed while the drive waited at neutral before started.
        """
        self.run_id, self.revision = run_id, revision
        self.started, self.simulated, self.emit = started, simulated, emit
        if course.raw.get("gps_free") is not True:
            raise ValueError("Local missions require GPS-free mode.")
        self.gps_free = True
        self.tuning = (MissionTuning.from_environment() if tuning == ENVIRONMENT
                       else MissionTuning(None) if tuning is None else tuning)
        self.sequence = 0
        self.records = []
        self._log_times = {}
        self.course, tuning_error = self._tuned_course(course)
        raw = self.course.raw
        self.gains = self.tuning.gains()
        self.allocation = self.gains.allocation(course.thrust)
        ekf_config = self.tuning.ekf_config() or EkfConfig.load()
        self.gyro_calibration = (gyro_calibrator.result(started, ekf_config) if gyro_calibrator is not None
                                 else GyroCalibration(False, "No gyro was read before the start."))
        self.state = LocalState(course.speed, started, ekf_config=ekf_config, thrust_model=course.thrust,
                                gyro_calibration=self.gyro_calibration)
        self.state.limits = self._limits()
        self.memory = CourseMemory(raw["association_gate_m"])
        self.guide = self._guidance()
        self.last_tick = started
        self.task_started = started
        self.last_tick_valid = False
        self.hold_since = None
        self.search_started = None
        self.index = 0
        self.task = None
        self.behavior = None
        self.slalom_passed = ()
        self.search = None
        self.leg = None
        self.phase = "ready"
        self.status = "running"
        self.reason = None
        self.last_command = None
        self.last_estimator = None
        self.task_failed = False
        self.inputs = {}
        thrust = self.state.ekf.thrust
        self._record(started, "mission_event", event="mission_start", gps_free=True,
                     simulated=simulated, course_id=raw["course_id"], course_version=raw["version"],
                     speed_version=course.speed.version, speed_calibration=course.speed.calibration,
                     thrust_calibration=thrust.calibration, hull=course.hull_id,
                     tuning_versions=self.tuning.versions(), tuning_error=tuning_error,
                     gyro_calibration=self.gyro_calibration.evidence())

    # Configuration.

    def _tuned_course(self, course):
        raw = {**course.raw, "tasks": [dict(task) for task in course.raw["tasks"]]}
        self.untuned = validate_raw(raw, course.length, course.beam)
        error = None
        overrides = self.tuning.overrides("autonomy")
        if overrides:
            defaults = self.tuning.watchers["autonomy"].section.base
            try:
                raw = validate_raw(apply_course_overrides(raw, overrides, defaults), course.length, course.beam)
            except (ValueError, TypeError, KeyError, IndexError) as failure:
                error = f"Autonomy tuning was not applied: {failure}"
                LOG.warning(error)
        return replace(course, raw=validate_raw(raw, course.length, course.beam)), error

    def _limits(self):
        """Hold limits, never looser than the EKF's own validity limits for this run."""
        raw, config = self.course.raw, self.state.ekf.config
        return EstimatorLimits(min(raw["estimator_hold_position_sigma_m"], config.max_position_sigma_m),
                               min(raw["estimator_hold_heading_sigma_rad"], config.max_heading_sigma_rad))

    def _guidance(self):
        return Guidance(None, self.course.raw["thrust_limit"], 0.25, gains=self.gains, allocation=self.allocation)

    def _poll_tuning(self, now):
        changed = self.tuning.poll()
        applied = {}
        if "autonomy" in changed:
            live = self.tuning.live_keys("autonomy")
            overrides = self.tuning.overrides("autonomy")
            # Without an override, a live field returns to the loaded course file's value.
            values = {key[1:]: overrides.get(key, self.untuned[key[1:]]) for key in live
                      if key.count("/") == 1 and key[1:] in self.untuned}
            for key in TIGHTEN_ONLY:
                if key in values and values[key] > self.course.raw[key]:
                    self._log("tuning-loosen", now, "Looser %s waits for the next mission.", key)
                    values[key] = self.course.raw[key]
            try:
                candidate = validate_raw({**self.course.raw, **values}, self.course.length, self.course.beam)
            except ValueError as error:
                self._log("tuning", now, "Live autonomy tuning rejected: %s", error, level=logging.WARNING)
            else:
                self.course.raw.update({key: candidate[key] for key in values})
                self.state.limits = self._limits()
                self.guide.speed_limit = self.course.raw["thrust_limit"]
                applied["autonomy"] = values
        if "guidance" in changed:
            try:
                gains = self.tuning.gains()
            except ValueError as error:
                self._log("tuning", now, "Live guidance tuning rejected: %s", error, level=logging.WARNING)
            else:
                self.gains = self.guide.gains = gains
                applied["guidance"] = True
        if applied:
            self._record(now, "mission_event", event="tuning_applied", sections=sorted(applied),
                         tuning_versions=self.tuning.versions())

    def _log(self, key, now, message, *args, level=logging.INFO):
        """Console logging at most once per LOG_INTERVAL_S per key. Full-rate data goes to records."""
        last = self._log_times.get(key)
        if last is None or not 0 <= now - last < LOG_INTERVAL_S:
            self._log_times[key] = now
            LOG.log(level, message, *args)

    # Records and lifecycle.

    @property
    def active(self):
        return self.status == "running"

    @property
    def task_name(self):
        return self.task["task"] if self.task else None

    def _record(self, now, kind, *, valid=True, **data):
        self.sequence += 1
        record = Record(self.run_id, "local-mission", self.sequence, now, self.revision, kind, valid, data)
        if self.emit is None:
            self.records.append(record)
        else:
            self.emit(record)

    def _judge(self, now, event):
        task = TASK_NUMBERS.get(self.task_name)
        self._record(now, "judge_event", task=task, event=event, confirmed=False,
                     event_id=f"{self.run_id}-{self.sequence + 1}")

    def stop(self, now, reason, *, status="stopped", operator=False):
        if self.active:
            if operator:
                self._record(now, "mission_event", event="operator_intervention", task=self.task_name, reason=reason)
                self._judge(now, "remote_intervention")
            if self.task is not None:
                self._record(now, "mission_task", event="task_end", task=self.task_name, outcome=status, reason=reason)
            self._record(now, "mission_event", event="mission_end", outcome=status, reason=reason,
                         estimator=dict(self.state.stats), buoys=self._map())
            self.status, self.reason, self.phase = status, reason, status
        return Command(status=self.status, reason=self.reason)

    def contact(self, now, marker):
        self._record(now, "mission_event", event="contact", task=self.task_name, marker=marker)
        self._judge(now, "buoy_contact")

    def _used(self, record):
        ref = record_reference(record)
        key = (record.kind, record.source, record.run_id, record.revision)
        previous = self.inputs.get(key)
        if record.kind == "boat_map":
            # Copy only provenance fields from the bounded perception payload.
            upstream = record.data.get("inputs")
            if isinstance(upstream, list):
                fields = ("source", "sequence", "capture_seconds", "revision", "valid")
                ref["inputs"] = [{field: item[field] for field in fields}
                                 for item in upstream[:12]
                                 if isinstance(item, dict) and all(field in item for field in fields)]
        self.inputs[key] = {**ref, "first_sequence": previous["first_sequence"] if previous else record.sequence}

    def ingest(self, record, now):
        # Allowlist the only records that can affect the estimate or requirements.
        if record.kind not in ("zed_yaw", "boat_map", "local_magnetometer", "pilot_thrust"):
            raise ValueError(f"GPS-free mission refuses input kind {record.kind!r}.")
        if not self.active or record.capture_seconds > now:
            return
        if record.kind == "zed_yaw":
            accepted = self.state.gyro(record)
        elif record.kind == "boat_map":
            # Fresh input, not low uncertainty: re-observations are how an uncertain estimate recovers.
            accepted = self.state.fresh(now) and self.memory.observe(record, self.state, now)
        elif record.kind == "local_magnetometer":
            accepted = (self.course.raw["magnetometer"] and self.state.fresh(now)
                        and record.valid and 0 <= now - record.capture_seconds <= 0.25
                        and self.state.magnetometer(record.data.get("heading_deg"), record.capture_seconds))
        else:
            # This is the already-applied mixer feedback, supplied by Pilot.
            thrust = record.data.get("forward_fraction")
            accepted = record.valid and finite(thrust) and abs(thrust) <= 1
            if accepted:
                self.state.set_thrust(thrust, record.capture_seconds)
        if accepted:
            self._used(record)

    def _phase(self, now, phase, **details):
        if self.phase != phase:
            self.phase = phase
            self._record(now, "mission_task", event=phase, task=self.task_name, **details)

    def _target(self):
        """The mapped point a behavior just committed to, for replay of its decisions."""
        if isinstance(self.behavior, Slalom) and self.behavior.target is not None:
            return {"target_m": [round(value, 3) for value in self.behavior.target],
                    "buoy_index": self.behavior.index}
        if isinstance(self.behavior, Gate) and self.behavior.geometry is not None:
            center, _, _, width = self.behavior.geometry
            return {"target_m": [round(value, 3) for value in center], "width_m": round(width, 3)}
        return {}

    def _map(self):
        return [{"id": buoy.id, "color": buoy.color, "xy_m": [round(buoy.x, 3), round(buoy.y, 3)],
                 "sightings": buoy.sightings} for buoy in self.memory.buoys.values() if buoy.confirmed]

    def _begin(self, now):
        self.task = self.course.tasks[self.index]
        self.task_started = now
        self.search = None
        name = self.task_name
        self._record(now, "mission_task", event="task_start", task=name, number=TASK_NUMBERS[name])
        if name not in ("gate", "slalom", "return"):
            self._finish(now, "skipped", "Behavior is a Phase 5 stub.")
            return
        if name == "return":
            self.behavior = Return(self.task, self.memory, self.slalom_passed)
        else:
            self.behavior = (Gate if name == "gate" else Slalom)(self.task, self.course)
        self.leg = self.task.get("transition")
        self.leg_origin = self.state.pose.xy
        self.leg_motion_s = 0.0
        self._phase(now, "transition" if self.leg else "acquire")

    def _finish(self, now, outcome, reason=None):
        self._record(now, "mission_task", event="task_end", task=self.task_name, outcome=outcome, reason=reason)
        if outcome == "complete":
            self._judge(now, "task_autonomous")
            self._judge(now, "gps_agnostic")
        elif outcome == "failed_skipped":
            self.task_failed = True
        if isinstance(self.behavior, Slalom) and outcome == "complete":
            self.slalom_passed = tuple(self.behavior.passed)
        self.index += 1
        self.task = self.behavior = None
        self.task_started = now
        self.guide = self._guidance()
        if self.index == len(self.course.tasks):
            if self.task_failed:
                self.stop(now, "Course sequence finished with a task failure.", status="partial")
            else:
                self.stop(now, "Course sequence finished.", status="complete")

    def _fallback(self, now, reason):
        if self.task["fallback"] == "abort":
            return self.stop(now, reason, status="aborted")
        self._finish(now, "failed_skipped", reason)
        return Command(status=self.status, reason=reason)

    def _demand(self, now, dt):
        pose = self.state.pose
        if self.leg is not None:
            heading = self.leg["heading_deg"]
            if "duration_s" in self.leg:
                if (self.last_tick_valid and self.state.thrust > 0.02
                        and abs(math.remainder(heading - pose.heading_deg, 360)) < 25):
                    self.leg_motion_s += dt
                if self.leg_motion_s < self.leg["duration_s"]:
                    return Demand(heading_deg=heading, slow=True)
            else:
                target = shift(self.leg_origin, vector(heading), self.leg["distance_m"])
                if project(pose.xy, target, vector(heading)) < -0.35:
                    # Drive through the leg's end at cruise rather than stopping on it.
                    return Demand(target=shift(target, vector(heading), 2.0))
            self.leg = None
            self._phase(now, "acquire")

        if isinstance(self.behavior, Return):
            self._phase(now, "execute")
            return self.behavior.step(pose)

        if self.phase != "execute":
            if not self.behavior.acquire(self.memory, pose, now):
                if self.search is None:
                    heading = self.task.get("transition", {}).get("heading_deg", self.task.get("heading_deg", 0))
                    mapped = [buoy.xy for buoy in self.memory.buoys.values() if buoy.confirmed]
                    self.search = Search(pose.xy, heading, self.course.raw["search_spacing_m"], mapped,
                                         self.course.length / 2 + self.course.raw["buoy_radius_m"] + 0.3)
                    self.search_started = now
                self._phase(now, "search")
                return self.search.step(pose)
            self.search = None
            self._phase(now, "execute", **self._target())
            if "transition" in self.task and not getattr(self.behavior, "index", 0):
                self._judge(now, "autonomous_transition")
        if not isinstance(self.behavior, Slalom):
            return self.behavior.step(pose)
        before = self.behavior.index, self.behavior.target is None
        demand = self.behavior.step(pose, self.memory, now)
        if self.behavior.target is not None and (self.behavior.index, False) != before:
            # Committed to the next buoy while passing the last one.
            self._record(now, "mission_task", event="execute", task=self.task_name, **self._target())
        elif demand.target is None and not demand.complete and not demand.error:
            self._phase(now, "acquire")
        return demand

    def _hold(self, now, status):
        self.guide.forward = 0.0
        self.guide.reset_rates()
        self.last_tick_valid = False
        last = self.state.last.capture_seconds if self.state.last else self.started
        if now - last > 2 or self.state.lost:
            return self.stop(now, "Local estimator is invalid.", status="aborted")
        if self.hold_since is None:
            self.hold_since = now
        if self.task is None and now - self.task_started >= self.course.tasks[self.index]["timeout_s"]:
            self._begin(now)
            return self._fallback(now, "Task inputs never became ready.")
        if now - self.hold_since >= self.course.raw["input_hold_timeout_s"]:
            if self.task is None:
                self._begin(now)
            return self._fallback(now, "Inputs stayed stale or uncertain for too long.")
        reason = status.reason if status.hold else "Waiting for fresh local pose and perception."
        self._log("hold", now, "Mission %s holding: %s", self.run_id, reason)
        return Command(status="holding", reason=reason)

    def step(self, now):
        if not self.active:
            return Command(status=self.status, reason=self.reason)
        dt = max(0.0, min(now - self.last_tick, 0.25))
        self.last_tick = now
        self._poll_tuning(now)
        raw = self.course.raw
        if now - self.started >= raw["mission_timeout_s"]:
            return self.stop(now, "Mission time limit reached.", status="aborted")
        if (self.task is None and self.course.tasks[self.index]["task"] not in ("gate", "slalom", "return")):
            self._begin(now)
            return Command(status=self.status)
        if self.task is not None and now - self.task_started >= self.task["timeout_s"]:
            return self._fallback(now, "Task timed out.")
        if (self.phase == "search" and self.search is not None
                and now - self.search_started >= raw["search_timeout_s"]):
            return self._fallback(now, "Search timed out.")
        status = self.last_estimator = self.state.status(now)
        if status.hold or not self.memory.current(now):
            return self._hold(now, status)
        self.hold_since = None
        if self.task is None:
            self._begin(now)
        demand = self._demand(now, dt)
        self.last_tick_valid = True
        if demand.error:
            return self._fallback(now, demand.error)
        if demand.complete:
            self._finish(now, "complete")
            return Command(status=self.status)
        if demand.target is None and demand.heading_deg is None:
            self.guide.forward = 0.0
            return Command(status="holding")
        pose = self.state.pose
        heading, remaining = demand.heading_deg, None
        if demand.target is not None:
            dx, dy = demand.target[0] - pose.x, demand.target[1] - pose.y
            remaining, heading = math.hypot(dx, dy), math.degrees(math.atan2(dx, dy))
        # A task's own cruise thrust replaces the course default; the thrust limit still caps both.
        cruise = min(raw["thrust_limit"], (self.task or {}).get("cruise_thrust", raw["cruise_thrust"]))
        cap = raw["search_thrust"] if self.phase == "search" else cruise
        if demand.slow:
            cap = min(self.gains.acquire_max_thrust, cap)
        if status.slow:
            cap = min(raw["estimator_slow_thrust"], cap)
        slowdown = 2 * remaining if remaining is not None and (self.phase == "search" or demand.slow) else None
        command = self.guide.steer(heading, pose.heading_deg, self.state.speed_mps, dt,
                                   distance=slowdown, forward_limit=cap)
        if status.slow:
            self._log("slow", now, "Mission %s slowing: %s", self.run_id, status.reason)
            command = replace(command, reason=status.reason)
        return command

    def record_command(self, now, command, outputs):
        self.last_command = command
        status = self.last_estimator
        self._record(now, "mission_command", valid=self.last_tick_valid and self.active,
                     task=self.task_name, phase=self.phase, gps_free=self.gps_free,
                     requested=[command.left, command.right], status=command.status, reason=command.reason,
                     velocity=None if command.surge_mps is None else [command.surge_mps, command.yaw_rate_radps],
                     outputs=outputs, inputs=list(self.inputs.values()), pose=list(self.state.pose.xy),
                     heading_deg=self.state.pose.heading_deg,
                     estimator=None if status is None else {
                         "valid": status.valid, "slow": status.slow, "hold": status.hold,
                         "position_sigma_m": status.position_sigma_m, "heading_sigma_rad": status.heading_sigma_rad})

    def status_snapshot(self):
        status = self.last_estimator
        return {"run_id": self.run_id, "active": self.active, "status": self.status, "reason": self.reason,
                "task": self.task_name, "phase": self.phase, "gps_free": self.gps_free,
                "command_status": self.last_command.status if self.last_command else "pending",
                "command_reason": self.last_command.reason if self.last_command else None,
                "simulated": self.simulated, "dock_m": self.memory.dock,
                "pose": {"x_m": self.state.pose.x, "y_m": self.state.pose.y,
                         "heading_deg": self.state.pose.heading_deg},
                "estimator": None if status is None else {
                    "valid": status.valid, "slow": status.slow, "hold": status.hold,
                    "position_sigma_m": status.position_sigma_m, "heading_sigma_rad": status.heading_sigma_rad},
                "gyro_calibration": {**self.gyro_calibration.evidence(), "applied": self.state.calibrated}}
