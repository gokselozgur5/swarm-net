"""Polygon boustrophedon (back-and-forth) sweep path generator."""

from __future__ import annotations

import math
from typing import Sequence

Point2D = tuple[float, float]


def _rotate(point: Point2D, angle_rad: float) -> Point2D:
    cos_a, sin_a = math.cos(angle_rad), math.sin(angle_rad)
    return (point[0] * cos_a - point[1] * sin_a, point[0] * sin_a + point[1] * cos_a)


def _intersect_scanline(poly: Sequence[Point2D], y: float) -> list[float]:
    xs: list[float] = []
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 <= y < y2) or (y2 <= y < y1):
            xs.append(x1 + (y - y1) * (x2 - x1) / (y2 - y1))
    xs.sort()
    return xs


def generate_boustrophedon_path(
    polygon: Sequence[Point2D],
    spacing: float,
    angle_deg: float = 0.0,
) -> list[Point2D]:
    """Generate a boustrophedon sweep path covering a 2D polygon."""
    if not math.isfinite(spacing) or not math.isfinite(angle_deg):
        raise ValueError("spacing and angle_deg must be finite")
    if len(polygon) < 3 or spacing <= 0.0:
        raise ValueError("polygon must have >= 3 vertices and spacing must be > 0")
    if any(not (math.isfinite(x) and math.isfinite(y)) for x, y in polygon):
        raise ValueError("polygon vertices must be finite")
    rad = math.radians(angle_deg)
    rotated = [_rotate(p, -rad) for p in polygon]
    ys = [p[1] for p in rotated]
    y_min, y_max = min(ys), max(ys)
    extent = y_max - y_min
    if extent <= 0.0:
        return []
    num_lanes = max(1, math.ceil(extent / spacing - 1e-9))
    max_lane_y = max(y_min + extent * 0.5, y_max - spacing * 0.5)
    path: list[Point2D] = []
    reverse = False
    for k in range(num_lanes):
        y = min(y_min + (k + 0.5) * spacing, max_lane_y)
        xs = _intersect_scanline(rotated, y)
        if len(xs) >= 2:
            seg = [(_rotate((xs[0], y), rad)), (_rotate((xs[-1], y), rad))]
            path.extend(reversed(seg) if reverse else seg)
            reverse = not reverse
    return path
