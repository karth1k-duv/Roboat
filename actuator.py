"""One-shot authorization for the detached bench servo and its simulator."""

import secrets


class ActuatorRejected(ValueError):
    pass


class ActuatorInterlock:
    def __init__(self):
        self.position = None
        self.lease = None
        self.ended_lease = None
        self.end_reason = None
        self.reset()

    def reset(self):
        self._reset("Actuator session ended. Arm again.")

    def _reset(self, reason):
        if self.lease is not None:
            self.ended_lease = self.lease
            self.end_reason = reason
        self.lease = None
        self.deadline = 0.0
        self.armed = False
        self.arm_pending = False
        self.pending_position = None
        self.reset_pending = True

    def expire(self, now):
        if self.lease is None:
            return
        if now >= self.deadline:
            self._reset("Actuator heartbeat timed out. Arm again.")

    def status(self):
        return {
            "online": self.position is not None and not self.reset_pending,
            "position": self.position,
            "armed": self.armed,
            "pending": self.pending_position is not None,
        }

    def arm(self, previous_lease, now, heartbeat_timeout):
        if not self.status()["online"]:
            raise ActuatorRejected("Waiting for the bench actuator link.")
        if self.pending_position is not None or self.armed:
            raise ActuatorRejected("An actuator command is already armed or pending.")
        if self.lease is not None and self.lease != previous_lease:
            raise ActuatorRejected("Another page is controlling the actuator.")
        self.lease = secrets.token_urlsafe(18)
        self.deadline = now + heartbeat_timeout if heartbeat_timeout is not None else float("inf")
        self.armed = True
        self.arm_pending = True

    def update(self, lease, now, heartbeat_timeout, position=None):
        if self.lease is None or lease != self.lease:
            if self.ended_lease is not None and lease == self.ended_lease:
                raise ActuatorRejected(self.end_reason)
            raise ActuatorRejected("Actuator session ended. Arm again.")
        if position is not None:
            if position not in ("A", "B") or not self.armed:
                raise ActuatorRejected("Arm the actuator before choosing A or B.")
            self.armed = False
            self.pending_position = position
        if heartbeat_timeout is not None:
            self.deadline = now + heartbeat_timeout

    def command(self):
        if self.lease is None:
            return "X"
        if self.arm_pending:
            return "R"
        return self.pending_position or "H"

    def acknowledge(self, command, position):
        self.position = position
        if command == "X":
            self.reset_pending = False
        elif command == "R":
            self.arm_pending = False
        elif command in ("A", "B"):
            self.pending_position = None
