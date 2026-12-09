"""Polygon geofence containment and boundary projection utilities."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

Point2D = tuple[float, float]


def _validate_inputs(point: Point2D, polygon: Sequence[Point2D]) -> None:
    """Validate that polygon has at least 3 vertices and all coordinates are finite."""
    if len(polygon) < 3:
        raise ValueError("polygon must have at least 3 vertices")
    px, py = point
    if not (math.isfinite(px) and math.isfinite(py)):
        raise ValueError("point coordinates must be finite")
    for vx, vy in polygon:
        if not (math.isfinite(vx) and math.isfinite(vy)):
            raise ValueError("polygon vertex coordinates must be finite")


def point_in_polygon(point: Point2D, polygon: Sequence[Point2D]) -> bool:
    """Return True if point is inside or on the boundary of polygon."""
    _validate_inputs(point, polygon)
    px, py = point
    inside = False
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if _on_segment(px, py, x1, y1, x2, y2):
            return True
        if (y1 > py) != (y2 > py):
            x_intersect = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
            if px < x_intersect:
                inside = not inside
    return inside


def _on_segment(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> bool:
    dx, dy = x2 - x1, y2 - y1
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq == 0.0:
        return (px - x1) ** 2 + (py - y1) ** 2 <= 1e-18
    cross = (px - x1) * dy - (py - y1) * dx
    if cross * cross > 1e-18 * seg_len_sq:
        return False
    return min(x1, x2) - 1e-9 <= px <= max(x1, x2) + 1e-9 and min(y1, y2) - 1e-9 <= py <= max(y1, y2) + 1e-9


def project_to_boundary(point: Point2D, polygon: Sequence[Point2D]) -> Point2D:
    """Project point onto the nearest point on the polygon boundary."""
    _validate_inputs(point, polygon)
    px, py = point
    best_pt: Point2D = polygon[0]
    best_dist_sq = float("inf")
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        seg_len_sq = dx * dx + dy * dy
        t = 0.0 if seg_len_sq == 0.0 else max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / seg_len_sq))
        cx, cy = x1 + t * dx, y1 + t * dy
        dist_sq = (px - cx) ** 2 + (py - cy) ** 2
        if dist_sq < best_dist_sq:
            best_dist_sq = dist_sq
            best_pt = (cx, cy)
    return best_pt


@dataclass(frozen=True)
class PolyFence:
    """2D polygon geofence."""

    vertices: tuple[Point2D, ...]

    def contains(self, point: Point2D) -> bool:
        return point_in_polygon(point, self.vertices)

    def clamp(self, point: Point2D) -> Point2D:
        return point if self.contains(point) else project_to_boundary(point, self.vertices)
