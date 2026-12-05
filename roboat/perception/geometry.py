"""Camera rays, ranging, and the optical -> sensor body -> boat -> map chain.

Optical frame (OpenCV): x right, y down, z forward. Sensor body frame
(roboat.core.mounts): X forward, Y left, Z up. Boat frame: X forward, Y port,
Z up from the top-deck center. Map: starboard_m = -Y, ahead_m = X.
"""

import math

from roboat.core.mounts import rotation_matrix, transform_point
from roboat.perception.types import Observation


WATER_MIN_DEPTH_M = 0.3
WATER_MAX_DEPTH_M = 60.0


def optical_to_body(point):
    x, y, z = point
    return (z, -x, -y)


def boat_point(mount, optical_point):
    return transform_point(mount, optical_to_body(optical_point))


def _boat_direction(mount, optical_vector):
    """Rotate an optical-frame direction into the boat frame (no translation)."""
    x, y, z = optical_to_body(optical_vector)
    return tuple(a * x + b * y + c * z for a, b, c in rotation_matrix(*mount.rpy_rad))


def map_coordinates(boat_xyz):
    """Return (starboard_m, ahead_m) for a boat-frame point."""
    x, y, _ = boat_xyz
    return (-y, x)


def bearing_deg(starboard_m, ahead_m):
    """Degrees clockwise from the bow, in (-180, 180]."""
    bearing = math.degrees(math.atan2(starboard_m, ahead_m))
    return bearing + 360.0 if bearing <= -180.0 else bearing


def _positive(value):
    return type(value) in (int, float) and math.isfinite(value) and value > 0


def stereo_depth(disparity_px, model):
    if model.baseline_m is None or not _positive(disparity_px):
        return None
    return model.fx * model.baseline_m / disparity_px


def size_depth(pixel_height, real_height_m, model):
    if not _positive(pixel_height) or not _positive(real_height_m):
        return None
    return model.fy * real_height_m / pixel_height


def water_depth(u, v, model, mount, water_z_m):
    """Optical depth where the pixel ray meets the water plane Z_boat = water_z_m.

    None when the ray points at or above the horizon, the camera is not above
    the plane, or the hit's optical depth is outside 0.3-60 m.
    """
    origin_z = mount.position_m[2]
    direction_z = _boat_direction(mount, model.ray(u, v))[2]
    if direction_z >= 0 or origin_z <= water_z_m:
        return None
    depth = (water_z_m - origin_z) / direction_z  # the optical ray has z == 1
    return depth if WATER_MIN_DEPTH_M <= depth <= WATER_MAX_DEPTH_M else None


def observe(detection, camera, model, mount, *, depth_m=None, range_source=None, ray=None):
    """Place a detection relative to the boat.

    ray is the optical-frame direction (z == 1) of the detection; by default
    the pinhole ray of its centroid. With a depth, the optical point is
    ray * depth_m, range_m is its straight-line distance from the optical
    center, and the bearing is that of the mapped point seen from the boat
    origin. Without one, the bearing is that of the ray direction in the boat
    frame: where the object appears from the origin at long range.
    """
    ray = model.ray(detection.u, detection.v) if ray is None else tuple(ray)
    if depth_m is None:
        starboard = ahead = range_source = range_m = None
        bearing = bearing_deg(*map_coordinates(_boat_direction(mount, ray)))
    else:
        if not _positive(depth_m):
            raise ValueError("Depth must be a positive finite number.")
        point = tuple(depth_m * axis for axis in ray)
        range_m = math.sqrt(sum(axis * axis for axis in point))
        starboard, ahead = map_coordinates(boat_point(mount, point))
        bearing = bearing_deg(starboard, ahead)
    return Observation(camera, detection.label, detection.kind, bearing, depth_m, range_source,
                       starboard, ahead, detection.score, detection.bbox, range_m)
