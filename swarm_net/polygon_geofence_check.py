"""2D polygon geofence inclusion, signed boundary distance, and violation classifier."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Sequence, Tuple

Point2D = Tuple[float, float]


class GeofenceMode(str, Enum):
    """Geofence enforcement mode."""

    KEEP_IN = "keep_in"
    KEEP_OUT = "keep_out"


@dataclass(frozen=True)
class GeofenceResult:
    """Result of a 2D polygon geofence evaluation."""

    inside: bool
    signed_distance_m: float
    violation: bool


def _point_to_segment_distance(p: Point2D, a: Point2D, b: Point2D) -> float:
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    len_sq = dx * dx + dy * dy
    if len_sq == 0.0:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len_sq))
    return math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy))


def _ray_cast_inside(point: Point2D, polygon: Sequence[Point2D]) -> bool:
    inside = False
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if (y1 > point[1]) != (y2 > point[1]):
            x_intersect = (x2 - x1) * (point[1] - y1) / (y2 - y1) + x1
            if point[0] < x_intersect:
                inside = not inside
    return inside


def polygon_geofence_check(
    polygon: Sequence[Point2D],
    point: Point2D,
    mode: GeofenceMode = GeofenceMode.KEEP_IN,
) -> GeofenceResult:
    """Evaluate point-in-polygon inclusion, signed boundary distance, and violation."""
    if len(polygon) < 3:
        raise ValueError("polygon must have at least 3 vertices")
    if not (math.isfinite(point[0]) and math.isfinite(point[1])):
        raise ValueError("query point coordinates must be finite")
    if any(not (math.isfinite(x) and math.isfinite(y)) for x, y in polygon):
        raise ValueError("polygon vertex coordinates must be finite")

    inside = _ray_cast_inside(point, polygon)
    min_dist = min(
        _point_to_segment_distance(point, polygon[i], polygon[(i + 1) % len(polygon)])
        for i in range(len(polygon))
    )
    signed_distance_m = min_dist if inside else -min_dist
    violation = (not inside) if mode == GeofenceMode.KEEP_IN else inside
    return GeofenceResult(inside=inside, signed_distance_m=signed_distance_m, violation=violation)
