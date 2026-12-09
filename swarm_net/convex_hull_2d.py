"""2D Andrew monotone-chain convex hull, shoelace area, and perimeter calculator."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable


@dataclass(frozen=True)
class Point2D:
    x: float
    y: float


@dataclass(frozen=True)
class ConvexHullResult:
    vertices: list[Point2D]
    area: float
    perimeter: float


def _cross(o: Point2D, a: Point2D, b: Point2D) -> float:
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x)


def _shoelace_area(vertices: list[Point2D]) -> float:
    n = len(vertices)
    if n < 3:
        return 0.0
    total = sum(
        vertices[i].x * vertices[(i + 1) % n].y
        - vertices[(i + 1) % n].x * vertices[i].y
        for i in range(n)
    )
    return 0.5 * abs(total)


def _polygon_perimeter(vertices: list[Point2D]) -> float:
    n = len(vertices)
    if n <= 1:
        return 0.0
    if n == 2:
        return 2.0 * math.hypot(
            vertices[0].x - vertices[1].x, vertices[0].y - vertices[1].y
        )
    return sum(
        math.hypot(
            vertices[i].x - vertices[(i + 1) % n].x,
            vertices[i].y - vertices[(i + 1) % n].y,
        )
        for i in range(n)
    )


def convex_hull_2d(points: Iterable[Point2D]) -> ConvexHullResult:
    """Compute the 2D convex hull, shoelace area, and perimeter."""
    pts = list(points)
    if not pts:
        raise ValueError("input point sequence must not be empty")
    for p in pts:
        if not (math.isfinite(p.x) and math.isfinite(p.y)):
            raise ValueError("all point coordinates must be finite")

    sorted_pts = sorted(set(pts), key=lambda p: (p.x, p.y))
    if len(sorted_pts) <= 2:
        return ConvexHullResult(
            vertices=sorted_pts,
            area=0.0,
            perimeter=_polygon_perimeter(sorted_pts),
        )

    hull: list[Point2D] = []
    for p in sorted_pts:
        while len(hull) >= 2 and _cross(hull[-2], hull[-1], p) <= 0.0:
            hull.pop()
        hull.append(p)

    lower_len = len(hull) + 1
    for p in reversed(sorted_pts[:-1]):
        while len(hull) >= lower_len and _cross(hull[-2], hull[-1], p) <= 0.0:
            hull.pop()
        hull.append(p)

    hull.pop()
    return ConvexHullResult(
        vertices=hull,
        area=_shoelace_area(hull),
        perimeter=_polygon_perimeter(hull),
    )
