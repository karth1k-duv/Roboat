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
    """One detection placed in the map frame (starboard_m, ahead_m)."""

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
