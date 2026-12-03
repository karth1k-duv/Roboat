"""Shared pose payload contract in the ROS body convention.

Every pose payload uses REP 103 axes: X forward, Y left, Z up, with yaw
positive counterclockwise seen from above. Distances are meters and angles
are radians. ``hull_calibrated`` stays false until a measured camera-to-hull
transform exists, so a camera pose is not yet a boat pose.
"""

from math import atan2, cos, isfinite, pi, sin

CONVENTION = "ros_rep103_x_forward_y_left_z_up_yaw_ccw"
TRACKING_KIND = "pose_tracking"
FUSED_KIND = "planar_pose"
TRACKING_CONTRACT = "roboat.pose_tracking.v1"
FUSED_CONTRACT = "roboat.planar_pose.v1"


def wrap_angle(angle):
    """Return the equivalent angle in [-pi, pi)."""
    return (angle + pi) % (2 * pi) - pi


def finite(value, label):
    if type(value) in (int, float) and isfinite(value):
        return float(value)
    raise ValueError(f"{label} must be a finite number.")


def yaw_from_quaternion(x, y, z, w):
    return atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def yaw_quaternion(yaw):
    """Return (x, y, z, w) for a rotation about +Z only."""
    return 0.0, 0.0, sin(yaw / 2), cos(yaw / 2)


def unit_quaternion(values, label="orientation_xyzw"):
    if not isinstance(values, list) or len(values) != 4:
        raise ValueError(f"{label} must be four numbers.")
    numbers = [finite(value, label) for value in values]
    norm = sum(value * value for value in numbers) ** 0.5
    if abs(norm - 1) > 1e-3:
        raise ValueError(f"{label} must be a unit quaternion.")
    return tuple(value / norm for value in numbers)


def vector(values, length, label):
    if not isinstance(values, list) or len(values) != length:
        raise ValueError(f"{label} must be {length} numbers.")
    return tuple(finite(value, label) for value in values)


def flags(record):
    """Return (position_valid, heading_valid), defaulting to record validity."""
    result = []
    for name in ("position_valid", "heading_valid"):
        value = record.data.get(name, record.valid)
        if type(value) is not bool:
            raise ValueError(f"{name} must be a boolean.")
        result.append(record.valid and value)
    return tuple(result)


def require_labels(record, *names):
    for name in names:
        value = record.data.get(name)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"{name} must be a nonempty string.")


def tracking_pose(record):
    """Validate a pose_tracking record and return its usable parts.

    Returns ``(position_m or None, orientation_xyzw or None, yaw or None)``.
    Invalid parts are None, so the caller never uses a pose the producer
    marked unusable.
    """
    if record.data.get("contract") != TRACKING_CONTRACT:
        raise ValueError(f"pose_tracking payload must declare {TRACKING_CONTRACT}.")
    if record.data.get("convention") != CONVENTION:
        raise ValueError(f"pose_tracking convention must be {CONVENTION}.")
    require_labels(record, "frame", "body_frame", "clock")
    position_valid, heading_valid = flags(record)
    position = vector(record.data.get("position_m"), 3, "position_m") if position_valid else None
    orientation = yaw = None
    if heading_valid:
        orientation = unit_quaternion(record.data.get("orientation_xyzw"))
        yaw = yaw_from_quaternion(*orientation)
        stated = finite(record.data.get("yaw_rad"), "yaw_rad")
        if abs(wrap_angle(stated - yaw)) > 1e-6:
            raise ValueError("yaw_rad does not match orientation_xyzw.")
    confidence = record.data.get("confidence")
    if confidence is not None and not 0 <= finite(confidence, "confidence") <= 1:
        raise ValueError("confidence must be between 0 and 1.")
    return position, orientation, yaw


def fused_pose(record):
    """Validate a planar_pose record and return (x, y, yaw) when fully valid."""
    if record.data.get("contract") != FUSED_CONTRACT:
        raise ValueError(f"planar_pose payload must declare {FUSED_CONTRACT}.")
    if record.data.get("convention") != CONVENTION:
        raise ValueError(f"planar_pose convention must be {CONVENTION}.")
    require_labels(record, "frame", "body_frame", "clock")
    position_valid, heading_valid = flags(record)
    if not (position_valid and heading_valid):
        return None
    x, y = vector(record.data.get("position_m"), 2, "position_m")
    yaw = finite(record.data.get("yaw_rad"), "yaw_rad")
    if not -pi <= yaw < pi:
        raise ValueError("yaw_rad must be wrapped to [-pi, pi).")
    return x, y, yaw
