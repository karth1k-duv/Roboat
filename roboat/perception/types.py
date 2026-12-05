"""Detections in one image and observations placed relative to the boat."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Detection:
    """One blob in one image, in pixels."""

    label: str
    kind: str
    u: float
    v: float
    bbox: tuple[int, int, int, int]
    area: int
    score: float


@dataclass(frozen=True)
class Observation:
    """One detection placed in the map frame (starboard_m, ahead_m).

    depth_m is the optical-frame depth z (along the camera axis). range_m is
    the straight-line distance from the camera's optical center (the left lens
    for a ZED) to the point, along the pixel ray: depth_m times the ray length.
    It equals depth_m only on the optical axis (at 40 degrees off axis it is
    about 31 % longer). Both are None when unranged.
    """

    camera: str
    label: str
    kind: str
    bearing_deg: float
    depth_m: float | None
    range_source: str | None
    starboard_m: float | None
    ahead_m: float | None
    score: float
    bbox: tuple[int, int, int, int]
    range_m: float | None = None
