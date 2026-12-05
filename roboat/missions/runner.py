"""Ordered, GPS-free course execution. Only Pilot or an offline caller applies commands."""

import math

from roboat.autonomy.goto import ACQUIRE_MAX_THRUST, Command, Guidance, finite
from roboat.core.records import Record, record_reference
from roboat.localization.course_memory import CourseMemory
from roboat.localization.local_state import LocalState, vector
from roboat.missions.behaviors import Demand, Gate, Return, Search, Slalom, distance, shift
from roboat.missions.mission_config import TASK_NUMBERS


def thrust_record(run_id, revision, sequence, now, pair, *, source):
    return Record(run_id, source, sequence, now, revision, "pilot_thrust", True,
                  {"forward_fraction": sum(pair) / 510.0, "applied_pwm": pair})


class Mission:
    def __init__(self, course, run_id, revision, started, *, simulated, emit=None):
        self.course, self.run_id, self.revision = course, run_id, revision
        self.started, self.simulated, self.emit = started, simulated, emit
        self.gps_free = course.raw["gps_free"]
        if self.gps_free is not True:
            raise ValueError("Local missions require GPS-free mode.")
        self.state = LocalState(course.speed, started)
        self.memory = CourseMemory()
        self.guide = Guidance(None, course.raw["thrust_limit"], 0.25)
        self.last_tick = started
        self.task_started = started
        self.last_tick_valid = False
        self.index = 0
        self.task = None
        self.behavior = None
        self.search = None
        self.leg = None
        self.phase = "ready"
        self.status = "running"
        self.reason = None
        self.last_command = None
        self.task_failed = False
        self.sequence = 0
        self.records = []
        self.inputs = {}
        self._record(started, "mission_event", event="mission_start", gps_free=True,
                     simulated=simulated, course_id=course.raw["course_id"], course_version=course.raw["version"],
                     speed_version=course.speed.version, speed_calibration=course.speed.calibration, hull=course.hull_id)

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
            self._record(now, "mission_event", event="mission_end", outcome=status, reason=reason)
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
            accepted = self.state.valid(now) and self.memory.observe(record, self.state, now)
        elif record.kind == "local_magnetometer":
            accepted = (self.course.raw["magnetometer"] and self.state.valid(now)
                        and record.valid and 0 <= now - record.capture_seconds <= 0.25
                        and self.state.magnetometer(record.data.get("heading_deg"), record.capture_seconds))
        else:
            # This is the already-applied mixer feedback, supplied by Pilot.
            thrust = record.data.get("forward_fraction")
            accepted = record.valid and finite(thrust) and abs(thrust) <= 1
            if accepted:
                self.state.thrust = thrust
        if accepted:
            self._used(record)

    def _phase(self, now, phase):
        if self.phase != phase:
            self.phase = phase
            self._record(now, "mission_task", event=phase, task=self.task_name)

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
            self.behavior = Return(self.task, self.memory)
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
        self.index += 1
        self.task = self.behavior = None
        self.task_started = now
        self.guide = Guidance(None, self.course.raw["thrust_limit"], 0.25)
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
                if distance(pose.xy, target) > 0.35:
                    return Demand(target=target, slow=True)
            self.leg = None
            self._phase(now, "acquire")

        if isinstance(self.behavior, Return):
            self._phase(now, "execute")
            return self.behavior.step(pose)

        if self.phase != "execute":
            if not self.behavior.acquire(self.memory, pose, now):
                if self.search is None:
                    heading = self.task.get("transition", {}).get("heading_deg", self.task.get("heading_deg", 0))
                    self.search = Search(pose.xy, heading, self.course.raw["search_spacing_m"])
                self._phase(now, "search")
                return self.search.step(pose)
            self.search = None
            self._phase(now, "execute")
            if "transition" in self.task and not getattr(self.behavior, "index", 0):
                self._judge(now, "autonomous_transition")
        demand = self.behavior.step(pose)
        if isinstance(self.behavior, Slalom) and self.behavior.target is None and not demand.complete:
            self._phase(now, "acquire")
        return demand

    def step(self, now):
        if not self.active:
            return Command(status=self.status, reason=self.reason)
        dt = max(0.0, min(now - self.last_tick, 0.25))
        self.last_tick = now
        if (self.task is None and self.course.tasks[self.index]["task"] not in ("gate", "slalom", "return")):
            self._begin(now)
            return Command(status=self.status)
        if self.task is not None and now - self.task_started >= self.task["timeout_s"]:
            return self._fallback(now, "Task timed out.")
        if not self.state.valid(now) or not self.memory.current(now):
            self.guide.forward = 0.0
            self.guide.last_error = None
            self.last_tick_valid = False
            if now - (self.state.last.capture_seconds if self.state.last else self.started) > 2 or self.state.lost:
                return self.stop(now, "Local estimator is invalid.", status="aborted")
            if self.task is None and now - self.task_started >= self.course.tasks[self.index]["timeout_s"]:
                self._begin(now)
                return self._fallback(now, "Task inputs never became ready.")
            return Command(status="holding", reason="Waiting for fresh local pose and perception.")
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
        cap = self.course.raw["search_thrust"] if self.phase == "search" else self.course.raw["cruise_thrust"]
        if demand.slow:
            cap = min(ACQUIRE_MAX_THRUST, cap)
        slowdown = 2 * remaining if remaining is not None and (self.phase != "execute" or demand.slow) else None
        return self.guide.steer(heading, pose.heading_deg, self.state.speed_mps, dt,
                                distance=slowdown,
                                forward_limit=cap)

    def record_command(self, now, command, outputs):
        self.last_command = command
        self._record(now, "mission_command", valid=self.last_tick_valid and self.active,
                     task=self.task_name, phase=self.phase, gps_free=self.gps_free,
                     requested=[command.left, command.right], status=command.status, reason=command.reason,
                     outputs=outputs, inputs=list(self.inputs.values()), pose=list(self.state.pose.xy),
                     heading_deg=self.state.pose.heading_deg)

    def status_snapshot(self):
        return {"run_id": self.run_id, "active": self.active, "status": self.status, "reason": self.reason,
                "task": self.task_name, "phase": self.phase, "gps_free": self.gps_free,
                "command_status": self.last_command.status if self.last_command else "pending",
                "command_reason": self.last_command.reason if self.last_command else None,
                "simulated": self.simulated, "dock_m": self.memory.dock,
                "pose": {"x_m": self.state.pose.x, "y_m": self.state.pose.y,
                         "heading_deg": self.state.pose.heading_deg}}
