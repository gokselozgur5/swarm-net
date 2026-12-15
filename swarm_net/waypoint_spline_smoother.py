"""Endpoint-preserving 2D/3D waypoint path smoother."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Sequence, Tuple

Waypoint = Tuple[float, float, float]


class SplineMethod(str, Enum):
    CHAIKIN = "chaikin"
    CATMULL_ROM = "catmull_rom"


@dataclass(frozen=True)
class SmootherConfig:
    method: SplineMethod = SplineMethod.CHAIKIN
    iterations: int = 2
    subdivisions: int = 4
    max_turn_rad: float = math.pi / 4.0


def _lerp(a: Waypoint, b: Waypoint, t: float) -> Waypoint:
    return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t)


def _chaikin_pass(pts: list[Waypoint]) -> list[Waypoint]:
    out = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        out.append(_lerp(a, b, 0.25))
        out.append(_lerp(a, b, 0.75))
    out.append(pts[-1])
    return out


def _catmull_rom_pass(pts: list[Waypoint], subdiv: int) -> list[Waypoint]:
    n, steps = len(pts), max(subdiv, 2)
    out: list[Waypoint] = []
    for i in range(n - 1):
        p0 = pts[0] if i == 0 else pts[i - 1]
        p1, p2 = pts[i], pts[i + 1]
        p3 = pts[i + 2] if i + 2 < n else pts[-1]
        for s in range(steps):
            t = s / steps
            t2, t3 = t * t, t * t * t
            out.append(tuple(
                0.5 * (
                    2.0 * p1[k]
                    + (-p0[k] + p2[k]) * t
                    + (2.0 * p0[k] - 5.0 * p1[k] + 4.0 * p2[k] - p3[k]) * t2
                    + (-p0[k] + 3.0 * p1[k] - 3.0 * p2[k] + p3[k]) * t3
                )
                for k in range(3)
            ))  # type: ignore[arg-type]
    out.append(pts[-1])
    return out


def smooth_waypoints(
    waypoints: Sequence[Sequence[float]],
    cfg: SmootherConfig | None = None,
) -> list[Waypoint]:
    """Smooth 2D/3D waypoints while preserving endpoints and bounding turn angles."""
    cfg = cfg or SmootherConfig()
    if not math.isfinite(cfg.max_turn_rad) or cfg.max_turn_rad <= 0.0:
        raise ValueError("max_turn_rad must be finite and positive")
    if cfg.method == SplineMethod.CHAIKIN and cfg.iterations > 8:
        raise ValueError("iterations exceed cap")
    if cfg.method == SplineMethod.CATMULL_ROM and cfg.subdivisions > 64:
        raise ValueError("subdivisions exceed cap")
    pts: list[Waypoint] = []
    for wp in waypoints:
        p = (float(wp[0]), float(wp[1]), float(wp[2]) if len(wp) > 2 else 0.0)
        if not all(math.isfinite(c) for c in p):
            raise ValueError("waypoints must have finite coordinates")
        pts.append(p)
    if len(pts) < 3:
        return pts
    if cfg.method == SplineMethod.CHAIKIN:
        if cfg.iterations < 1:
            raise ValueError("iterations must be at least 1")
        for _ in range(max(cfg.iterations, 1)):
            pts = _chaikin_pass(pts)
    else:
        if cfg.subdivisions < 2:
            raise ValueError("subdivisions must be at least 2")
        pts = _catmull_rom_pass(pts, cfg.subdivisions)
    for _ in range(4):
        changed = False
        for i in range(1, len(pts) - 1):
            a, b, c = pts[i - 1], pts[i], pts[i + 1]
            v1 = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
            v2 = (c[0] - b[0], c[1] - b[1], c[2] - b[2])
            n1, n2 = math.sqrt(sum(x * x for x in v1)), math.sqrt(sum(x * x for x in v2))
            if (0.0 < n1 <= 1e-9) or (0.0 < n2 <= 1e-9):
                raise ValueError("segment length must exceed 1e-9")
            if n1 > 1e-9 and n2 > 1e-9:
                cos_a = max(-1.0, min(1.0, sum(x * y for x, y in zip(v1, v2)) / (n1 * n2)))
                if math.acos(cos_a) > cfg.max_turn_rad:
                    pts[i] = _lerp(b, _lerp(a, c, 0.5), 0.5)
                    changed = True
        if not changed:
            break
    return pts
