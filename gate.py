"""Two-buoy gate guidance and a dry-run model for the pilot page."""

from dataclasses import dataclass
from math import atan2, cos, isfinite, radians, sin


@dataclass(frozen=True)
class GatePose:
    """Boat center in the gate frame. The gate is at y=0; +x is to starboard."""

    x: float
    y: float
    heading: float  # Radians clockwise from straight through the gate.


def yaw_error(angle):
    return atan2(sin(angle), cos(angle))


def advance_pose(pose, applied, dt, current=0.05):
    left, right = (pwm / 255 for pwm in applied)
    heading = yaw_error(pose.heading + 0.8 * (left - right) * dt)
    speed = 0.9 * (left + right)
    return GatePose(
        pose.x + (speed * sin(heading) + current) * dt,
        pose.y + speed * cos(heading) * dt,
        heading,
    )


class GateNavigator:
    def __init__(self, opening_m, length_m, beam_m):
        self.opening = opening_m
        self.half_length = length_m / 2
        self.half_beam = beam_m / 2
        self.phase = "acquire"
        self.message = "Acquiring both buoys."
        self.started = None
        self.last_pair = None
        self.pair_samples = 0

    @property
    def active(self):
        return self.phase in ("acquire", "approach", "crossing")

    def abort(self, reason):
        if self.active:
            self.phase = "aborted"
            self.message = reason
        return 0.0, 0.0

    def command(self, now, pose, pair_visible):
        if not self.active:
            return 0.0, 0.0
        if pose is None or not all(isfinite(v) for v in (pose.x, pose.y, pose.heading)):
            return self.abort("Boat position lost. Run stopped.")
        if self.started is None:
            self.started = self.last_pair = now
        if now - self.started >= 35:
            return self.abort("Gate run timed out.")

        along = abs(cos(pose.heading))
        across = abs(sin(pose.heading))
        hull_extent = self.half_length * along + self.half_beam * across
        side_extent = self.half_length * across + self.half_beam * along
        if self.opening / 2 <= self.half_beam + 0.2 or (
            abs(pose.y) <= hull_extent + 0.2
            and abs(pose.x) + side_extent + 0.2 >= self.opening / 2
        ):
            return self.abort("Insufficient buoy clearance. Run stopped.")

        if self.phase != "crossing":
            if not pair_visible:
                self.phase = "acquire"
                self.message = "Waiting for both buoys."
                self.pair_samples = 0
                if now - self.last_pair >= 0.65:
                    return self.abort("Buoy pair lost before crossing. Run stopped.")
                return 0.0, 0.0
            self.last_pair = now
            self.pair_samples += 1
            if self.pair_samples < 3:
                return 0.0, 0.0

            self.phase = "approach"
            self.message = "Lining up with the gate."
            aligned = abs(pose.x) <= 0.5 and abs(yaw_error(pose.heading)) <= radians(14)
            if -4.2 <= pose.y < -hull_extent and aligned:
                self.phase = "crossing"
                self.message = "Crossing the gate."
            elif pose.y >= -3.5:
                return self.abort("Boat did not line up before the gate. Run stopped.")

        if self.phase == "crossing" and pose.y >= hull_extent + 0.35:
            self.phase = "complete"
            self.message = "Gate cleared. Simulated motors stopped."
            return 0.0, 0.0

        desired_heading = atan2(-pose.x, 2.8)
        error = yaw_error(desired_heading - pose.heading)
        turn = max(-0.45, min(0.45, 1.2 * error))
        speed = 0.48 if self.phase == "crossing" else 0.65
        return speed * max(0, cos(error)), turn


class GateSimulation:
    """Integrate reported PWM and synthesize visibility from one bow camera."""

    buoy_half_spacing = 2.0
    buoy_radius = 0.18
    boat_length = 3.4
    boat_beam = 1.0

    def __init__(self, *, dimensions=None, half_spacing=None, initial_pose=None, current=0.05):
        if dimensions is not None:
            self.boat_length, self.boat_beam = dimensions
        if half_spacing is not None:
            self.buoy_half_spacing = half_spacing
        opening = 2 * (self.buoy_half_spacing - self.buoy_radius)
        self.navigator = GateNavigator(opening, self.boat_length, self.boat_beam)
        self.pose = initial_pose or GatePose(1.2, -9.0, radians(-9))
        self.current = current
        self.last_update = None
        self.pair_visible = self._see_pair()

    def _see_pair(self):
        camera_x = self.pose.x + 1.15 * sin(self.pose.heading)
        camera_y = self.pose.y + 1.15 * cos(self.pose.heading)
        angles = (
            yaw_error(atan2(buoy_x - camera_x, -camera_y) - self.pose.heading)
            for buoy_x in (-self.buoy_half_spacing, self.buoy_half_spacing)
        )
        return all(abs(angle) < radians(48) for angle in angles)

    @classmethod
    def manual(cls):
        """A still-water practice course for manual driving, with no guidance."""
        trial = cls(current=0.0)
        trial.navigator.phase = "manual"
        trial.navigator.message = "Simulated drive. Steer around the practice buoys."
        return trial

    def coast(self, now, applied):
        """Advance the pose from reported PWM without commanding anything."""
        dt = 0 if self.last_update is None else min(0.1, now - self.last_update)
        self.last_update = now
        self.pose = advance_pose(self.pose, applied, dt, self.current)
        self.pair_visible = self._see_pair()

    def update(self, now, applied, *, pair_available=True, pose_available=True):
        dt = 0 if self.last_update is None else min(0.1, now - self.last_update)
        self.last_update = now
        self.pose = advance_pose(self.pose, applied, dt, self.current)
        self.pair_visible = pair_available and self._see_pair()
        return self.navigator.command(now, self.pose if pose_available else None, self.pair_visible)

    def status(self):
        return {
            "phase": self.navigator.phase,
            "message": self.navigator.message,
            "x": round(self.pose.x, 3),
            "y": round(self.pose.y, 3),
            "heading": round(self.pose.heading, 3),
            "buoy_half_spacing": self.buoy_half_spacing,
            "boat_length": self.boat_length,
            "boat_beam": self.boat_beam,
            "pair_visible": self.pair_visible,
        }
