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
        self._reset("Servo session ended. Choose a position again.")

    def _reset(self, reason):
        if self.lease is not None:
            self.ended_lease = self.lease
            self.end_reason = reason
        self.lease = None
        self.deadline = 0.0
        self.armed = False
        self.arm_pending = False
        self.pending_position = None
        self.one_click = False
        self.reset_pending = True

    def expire(self, now):
        if self.lease is None:
            return
        if now >= self.deadline:
            self._reset("Servo heartbeat timed out. Choose a position again.")

    def status(self):
        return {
            "online": self.position is not None and not self.reset_pending,
            "position": self.position,
            "armed": self.armed,
            "pending": self.pending_position is not None,
        }

    def arm(self, previous_lease, now, heartbeat_timeout):
        if not self.status()["online"]:
            raise ActuatorRejected("Waiting for the bench servo link.")
        if self.pending_position is not None or self.armed:
            raise ActuatorRejected("A servo command is already armed or pending.")
        if self.lease is not None and self.lease != previous_lease:
            raise ActuatorRejected("Another page is controlling the servo.")
        self.lease = secrets.token_urlsafe(18)
        self.deadline = now + heartbeat_timeout if heartbeat_timeout is not None else float("inf")
        self.armed = True
        self.arm_pending = True
        self.one_click = False

    def _require_lease(self, lease):
        if self.lease is None or lease != self.lease:
            if self.ended_lease is not None and lease == self.ended_lease:
                raise ActuatorRejected(self.end_reason)
            raise ActuatorRejected("Servo session ended. Choose a position again.")

    def move(self, lease, now, heartbeat_timeout, position):
        if lease is not None:
            self._require_lease(lease)
        self.arm(lease, now, heartbeat_timeout)
        self.one_click = True
        self.update(self.lease, now, heartbeat_timeout, position)

    def update(self, lease, now, heartbeat_timeout, position=None):
        self._require_lease(lease)
        if position is not None:
            if position not in ("A", "B") or not self.armed:
                raise ActuatorRejected("Arm the servo before choosing A or B.")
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
