"""Pure PWM allocation shared by the pilot and offline simulations."""

MOTOR_MODEL_AMPS = 30.0
MAX_BUDGET_AMPS = 2 * MOTOR_MODEL_AMPS


MAX_TRIM = 30


def mix(forward, turn, power, max_total_pwm=200, budget_amps=MAX_BUDGET_AMPS, trim=0):
    """Positive trim lowers the right motor by that percent, negative lowers the left."""
    left, right = forward + turn, forward - turn
    scale = max(1, abs(left), abs(right))
    limit = power * 255 // 100
    left = left * limit / scale * (1 - max(0, -trim) / 100)
    right = right * limit / scale * (1 - max(0, trim) / 100)
    left, right = int(left), int(right)
    total = abs(left) + abs(right)
    # This is an open-loop PWM allocation model. Real current is unmeasured.
    budget = min(max_total_pwm * 255 // 100, int(budget_amps * 255 / MOTOR_MODEL_AMPS))
    if total > budget:
        left, right = int(left * budget / total), int(right * budget / total)
    return left, right
