"""Concave 3D prism geofence containment, signed distance, and push-out recovery."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Sequence

from swarm_net.models import Vec3

Point2D = tuple[float, float]


class FenceMode(str, Enum):
    """Enforcement polarity of a 3D prism geofence."""

    KEEP_IN = "keep_in"
    KEEP_OUT = "keep_out"


@dataclass(frozen=True)
class GeofenceEvaluation:
    """Result of evaluating a 3D position against a geofence."""

    inside: bool
    signed_distance: float
    push_out: Vec3
    clamped_point: Vec3


def _polygon_area_2d(vertices: Sequence[Point2D]) -> float:
    """Compute signed shoelace area of a 2D polygon."""
    n = len(vertices)
    return 0.5 * sum(
        vertices[i][0] * vertices[(i + 1) % n][1] - vertices[(i + 1) % n][0] * vertices[i][1]
        for i in range(n)
    )


def _validate_vertices(vertices: Sequence[Point2D]) -> tuple[Point2D, ...]:
    """Validate polygon vertex count, finiteness, and non-zero area."""
    pts = tuple((float(x), float(y)) for x, y in vertices)
    if len(pts) < 3 or not all(math.isfinite(x) and math.isfinite(y) for x, y in pts):
        raise ValueError("polygon requires at least 3 finite vertices")
    if abs(_polygon_area_2d(pts)) <= 1e-12:
        raise ValueError("polygon area must be non-zero")
    return pts


def _on_segment_2d(
    px: float, py: float, x1: float, y1: float, x2: float, y2: float, tol: float = 1e-9
) -> bool:
    """Return True if point (px, py) lies on segment [(x1, y1), (x2, y2)]."""
    dx, dy = x2 - x1, y2 - y1
    seg_len = math.hypot(dx, dy)
    if seg_len <= tol:
        return math.hypot(px - x1, py - y1) <= tol
    if abs((px - x1) * dy - (py - y1) * dx) > tol * seg_len:
        return False
    return min(x1, x2) - tol <= px <= max(x1, x2) + tol and min(y1, y2) - tol <= py <= max(y1, y2) + tol


def point_in_polygon_2d(x: float, y: float, vertices: Sequence[Point2D]) -> bool:
    """Return True if (x, y) is inside or on the boundary of a 2D polygon."""
    n = len(vertices)
    inside = False
    for i in range(n):
        x1, y1 = vertices[i]
        x2, y2 = vertices[(i + 1) % n]
        if _on_segment_2d(x, y, x1, y1, x2, y2):
            return True
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def closest_point_on_polygon_2d(
    x: float, y: float, vertices: Sequence[Point2D]
) -> tuple[float, float, float]:
    """Return (cx, cy, distance) of the nearest boundary point on a 2D polygon."""
    best_x, best_y = vertices[0]
    best_dist = float("inf")
    for i, (x1, y1) in enumerate(vertices):
        x2, y2 = vertices[(i + 1) % len(vertices)]
        dx, dy = x2 - x1, y2 - y1
        len_sq = dx * dx + dy * dy
        t = 0.0 if len_sq == 0.0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / len_sq))
        cx, cy = x1 + t * dx, y1 + t * dy
        dist = math.hypot(x - cx, y - cy)
        if dist < best_dist:
            best_dist, best_x, best_y = dist, cx, cy
    return best_x, best_y, best_dist


def prism_signed_distance(
    point: Vec3, vertices: Sequence[Point2D], min_alt: float, max_alt: float
) -> float:
    """Return exact Euclidean SDF to a 3D prism (negative inside, positive outside)."""
    if not point.is_finite():
        raise ValueError("position must be finite")
    in_poly = point_in_polygon_2d(point.x, point.y, vertices)
    _, _, dist_2d = closest_point_on_polygon_2d(point.x, point.y, vertices)
    d_xy = -dist_2d if in_poly else dist_2d
    d_z = max(min_alt - point.z, point.z - max_alt)
    return min(max(d_xy, d_z), 0.0) + math.hypot(max(d_xy, 0.0), max(d_z, 0.0))


@dataclass(frozen=True)
class Geofence3DPoly:
    """Concave 3D polygon prism geofence supporting keep-in and keep-out modes."""

    vertices: tuple[Point2D, ...]
    min_alt: float
    max_alt: float
    mode: FenceMode = FenceMode.KEEP_IN

    def __post_init__(self) -> None:
        object.__setattr__(self, "vertices", _validate_vertices(self.vertices))
        object.__setattr__(self, "mode", FenceMode(self.mode))
        if not (math.isfinite(self.min_alt) and math.isfinite(self.max_alt)):
            raise ValueError("altitude bounds must be finite")
        if self.max_alt <= self.min_alt:
            raise ValueError("max_alt must be greater than min_alt")

    def contains(self, point: Vec3) -> bool:
        """Return True if point is inside the permitted 3D geofence region."""
        if not point.is_finite():
            raise ValueError("position must be finite")
        in_prism = (
            self.min_alt <= point.z <= self.max_alt
            and point_in_polygon_2d(point.x, point.y, self.vertices)
        )
        return in_prism if self.mode is FenceMode.KEEP_IN else not in_prism

    def signed_distance(self, point: Vec3) -> float:
        """Return SDF to allowed boundary (negative inside allowed, positive outside)."""
        sdf = prism_signed_distance(point, self.vertices, self.min_alt, self.max_alt)
        return sdf if self.mode is FenceMode.KEEP_IN else -sdf

    def push_out_vector(self, point: Vec3) -> Vec3:
        """Return minimal 3D displacement vector moving point onto/into allowed region."""
        if self.contains(point):
            return Vec3(0.0, 0.0, 0.0)
        cx, cy, dist_2d = closest_point_on_polygon_2d(point.x, point.y, self.vertices)
        if self.mode is FenceMode.KEEP_IN:
            in_poly = point_in_polygon_2d(point.x, point.y, self.vertices)
            dx, dy = (0.0, 0.0) if in_poly else (cx - point.x, cy - point.y)
            dz = (
                self.min_alt - point.z
                if point.z < self.min_alt
                else (self.max_alt - point.z if point.z > self.max_alt else 0.0)
            )
            return Vec3(dx, dy, dz)
        dz_low, dz_high = self.min_alt - point.z, self.max_alt - point.z
        dz = dz_low if abs(dz_low) <= abs(dz_high) else dz_high
        return Vec3(cx - point.x, cy - point.y, 0.0) if dist_2d <= abs(dz) else Vec3(0.0, 0.0, dz)

    def clamp(self, point: Vec3) -> Vec3:
        """Project an out-of-bounds point to the nearest allowed boundary point."""
        v = self.push_out_vector(point)
        return Vec3(point.x + v.x, point.y + v.y, point.z + v.z)

    def evaluate(self, point: Vec3) -> GeofenceEvaluation:
        """Evaluate containment, signed distance, and push-out recovery for point."""
        push = self.push_out_vector(point)
        clamped = Vec3(point.x + push.x, point.y + push.y, point.z + push.z)
        return GeofenceEvaluation(
            inside=self.contains(point),
            signed_distance=self.signed_distance(point),
            push_out=push,
            clamped_point=clamped,
        )

    def evaluate_swarm(self, positions: dict[str, Vec3]) -> dict[str, GeofenceEvaluation]:
        """Evaluate all drone positions in a swarm against this geofence."""
        return {drone_id: self.evaluate(pos) for drone_id, pos in positions.items()}
