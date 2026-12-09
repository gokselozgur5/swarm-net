"""2D Oriented Bounding Box (OBB) SAT collision and MTV solver."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Obb2D:
    cx: float
    cy: float
    half_w: float
    half_h: float
    angle_rad: float


@dataclass(frozen=True)
class SatCollisionResult:
    colliding: bool
    mtv_x: float
    mtv_y: float
    penetration_depth: float


def validate_obb(obb: Obb2D) -> None:
    vals = (obb.cx, obb.cy, obb.half_w, obb.half_h, obb.angle_rad)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("OBB parameters must be finite.")
    if obb.half_w <= 0.0 or obb.half_h <= 0.0:
        raise ValueError("OBB half-extents must be positive.")


def _obb_axes(angle_rad: float) -> tuple[tuple[float, float], tuple[float, float]]:
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return ((c, s), (-s, c))


def check_obb_2d_sat(a: Obb2D, b: Obb2D) -> SatCollisionResult:
    validate_obb(a)
    validate_obb(b)
    axes_a, axes_b = _obb_axes(a.angle_rad), _obb_axes(b.angle_rad)
    dx, dy = b.cx - a.cx, b.cy - a.cy
    min_overlap, best_axis = math.inf, (1.0, 0.0)
    for ax, ay in axes_a + axes_b:
        ra = a.half_w * abs(axes_a[0][0] * ax + axes_a[0][1] * ay) + a.half_h * abs(axes_a[1][0] * ax + axes_a[1][1] * ay)
        rb = b.half_w * abs(axes_b[0][0] * ax + axes_b[0][1] * ay) + b.half_h * abs(axes_b[1][0] * ax + axes_b[1][1] * ay)
        overlap = (ra + rb) - abs(dx * ax + dy * ay)
        if overlap <= 0.0:
            return SatCollisionResult(False, 0.0, 0.0, 0.0)
        if overlap < min_overlap:
            min_overlap = overlap
            sign = -1.0 if (dx * ax + dy * ay) < 0.0 else 1.0
            best_axis = (ax * sign, ay * sign)
    return SatCollisionResult(True, best_axis[0] * min_overlap, best_axis[1] * min_overlap, min_overlap)
