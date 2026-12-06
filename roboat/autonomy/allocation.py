"""The single map from a body-velocity request to Pilot's motor mixer.

Planners request surge (m/s, forward positive) and yaw rate (rad/s, CCW positive,
REP 103). This module turns that request into the signed forward and turn
fractions Pilot's drive packets use and into PWM pairs through drive_math.mix,
including split mode (U92s drive, Minn Kotas steer). Change motors here only.
"""

from dataclasses import dataclass
from functools import lru_cache
import logging
import math

from roboat.core.drive_math import MAX_BUDGET_AMPS, mix
from roboat.localization.ekf import ThrustSpeedConfig


LOG = logging.getLogger(__name__)
MOTOR_SETS = ("all", "minn_kota", "u92", "split")
# Offline test hull: heading rate is 0.8 (left - right) rad/s, and turn t gives left - right = 2t.
DEFAULT_YAW_RATE_PER_TURN_RADPS = 1.6
FALLBACK_THRUST = ThrustSpeedConfig(0.1, ((-1.0, -1.8), (0.0, 0.0), (1.0, 1.8)))


def _clamp(value, limit=1.0):
    return max(-limit, min(limit, value))


@dataclass(frozen=True)
class BodyVelocity:
    surge_mps: float
    yaw_rate_radps: float  # Positive is a port (counterclockwise) turn.

    def __post_init__(self):
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (self.surge_mps, self.yaw_rate_radps)):
            raise ValueError("Body velocity must be finite.")


@dataclass(frozen=True)
class AllocationModel:
    thrust: ThrustSpeedConfig
    yaw_rate_per_turn_radps: float = DEFAULT_YAW_RATE_PER_TURN_RADPS
    forward_deadband: float = 0.0
    turn_deadband: float = 0.0

    def __post_init__(self):
        if not (math.isfinite(self.yaw_rate_per_turn_radps) and 0.05 <= self.yaw_rate_per_turn_radps <= 10):
            raise ValueError("yaw_rate_per_turn_radps must be between 0.05 and 10.")
        for name in ("forward_deadband", "turn_deadband"):
            value = getattr(self, name)
            if not (math.isfinite(value) and 0 <= value < 0.5):
                raise ValueError(f"{name} must be in [0, 0.5).")

    def velocity(self, forward, turn):
        """Express signed thrust and turn fractions as the body velocity they request."""
        return BodyVelocity(self.thrust.target_surge_mps(_clamp(forward)), -_clamp(turn) * self.yaw_rate_per_turn_radps)

    def fractions(self, velocity):
        """Invert velocity() with deadbands. Positive turn drives the left motor harder (starboard turn)."""
        forward = _clamp(self.thrust.thrust_for_surge(velocity.surge_mps))
        turn = _clamp(-velocity.yaw_rate_radps / self.yaw_rate_per_turn_radps)
        if abs(forward) < self.forward_deadband:
            forward = 0.0
        if abs(turn) < self.turn_deadband:
            turn = 0.0
        return forward, turn


@lru_cache(maxsize=1)
def default_model():
    try:
        thrust = ThrustSpeedConfig.load()
    except (OSError, ValueError) as error:
        LOG.warning("Using the built-in thrust model (%s)", error)
        thrust = FALLBACK_THRUST
    return AllocationModel(thrust)


@dataclass(frozen=True)
class Allocation:
    minn_kota: tuple[int, int]
    u92: tuple[int, int]


def allocate(forward, turn, power, *, motors="all", max_total_pwm=200, budget_amps=MAX_BUDGET_AMPS,
             trim=0, u92_trim=0):
    """Map signed forward/turn fractions to the Minn Kota and U92 PWM pairs."""
    if motors not in MOTOR_SETS:
        raise ValueError(f"motors must be one of {', '.join(MOTOR_SETS)}.")
    limits = (power, max_total_pwm, budget_amps)
    if motors == "split":
        return Allocation(mix(0, turn, *limits, trim), mix(forward, 0, *limits, u92_trim))
    return Allocation(mix(forward, turn, *limits, trim) if motors != "u92" else (0, 0),
                      mix(forward, turn, *limits, u92_trim) if motors != "minn_kota" else (0, 0))


def allocate_velocity(velocity, power, *, model=None, **limits):
    forward, turn = (model or default_model()).fractions(velocity)
    return allocate(forward, turn, power, **limits)
