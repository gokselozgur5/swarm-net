"""2D Pure Pursuit curvature and steering-rate path tracker."""

from dataclasses import dataclass
import math
from typing import Sequence, Tuple

Point2D = Tuple[float, float]


@dataclass(frozen=True)
class PurePursuitConfig:
    base_lookahead_m: float = 2.0
    lookahead_gain_s: float = 0.5
    min_lookahead_m: float = 1.0
    max_lookahead_m: float = 25.0
    max_curvature: float = 1.0


@dataclass(frozen=True)
class PurePursuitCommand:
    curvature_rad_per_m: float
    yaw_rate_rad_s: float
    lookahead_point: Point2D
    lookahead_distance_m: float


def adaptive_lookahead(speed_mps: float, cfg: PurePursuitConfig) -> float:
    if not math.isfinite(speed_mps) or speed_mps < 0.0:
        raise ValueError("speed must be finite and non-negative")
    if (
        not math.isfinite(cfg.base_lookahead_m)
        or not math.isfinite(cfg.lookahead_gain_s)
        or not math.isfinite(cfg.min_lookahead_m)
        or not math.isfinite(cfg.max_lookahead_m)
        or not math.isfinite(cfg.max_curvature)
        or cfg.min_lookahead_m <= 0.0
        or cfg.max_lookahead_m < cfg.min_lookahead_m
        or cfg.max_curvature <= 0.0
    ):
        raise ValueError("invalid lookahead or curvature bounds")
    raw = cfg.base_lookahead_m + cfg.lookahead_gain_s * speed_mps
    return max(cfg.min_lookahead_m, min(cfg.max_lookahead_m, raw))


def _circle_segment_intersection(c: Point2D, r: float, a: Point2D, b: Point2D) -> Point2D | None:
    dx, dy = b[0] - a[0], b[1] - a[1]
    fx, fy = a[0] - c[0], a[1] - c[1]
    aa = dx * dx + dy * dy
    if 0.0 < aa <= 1e-12:
        raise ValueError("segment length squared must exceed 1e-12")
    if aa <= 1e-12:
        return None
    bb = 2.0 * (fx * dx + fy * dy)
    cc = fx * fx + fy * fy - r * r
    disc = bb * bb - 4.0 * aa * cc
    if disc < 0.0:
        return None
    sq = math.sqrt(disc)
    for t in ((-bb + sq) / (2.0 * aa), (-bb - sq) / (2.0 * aa)):
        if 0.0 <= t <= 1.0:
            return (a[0] + t * dx, a[1] + t * dy)
    return None


def compute_pure_pursuit(pos: Point2D, heading_rad: float, speed_mps: float, path: Sequence[Point2D], cfg: PurePursuitConfig = PurePursuitConfig()) -> PurePursuitCommand:
    if not path:
        raise ValueError("path must not be empty")
    if not (math.isfinite(pos[0]) and math.isfinite(pos[1]) and math.isfinite(heading_rad)):
        raise ValueError("pose must be finite")
    if any(not (math.isfinite(p[0]) and math.isfinite(p[1])) for p in path):
        raise ValueError("path contains non-finite coordinate")
    ld = adaptive_lookahead(speed_mps, cfg)
    target = path[-1]
    for i in range(len(path) - 2, -1, -1):
        hit = _circle_segment_intersection(pos, ld, path[i], path[i + 1])
        if hit is not None:
            target = hit
            break
    dx, dy = target[0] - pos[0], target[1] - pos[1]
    dist_sq = dx * dx + dy * dy
    local_y = -math.sin(heading_rad) * dx + math.cos(heading_rad) * dy
    if 0.0 < dist_sq <= 1e-12:
        raise ValueError("lookahead distance squared must exceed 1e-12")
    kappa = 0.0 if dist_sq <= 1e-12 else max(-cfg.max_curvature, min(cfg.max_curvature, 2.0 * local_y / dist_sq))
    return PurePursuitCommand(curvature_rad_per_m=kappa, yaw_rate_rad_s=kappa * speed_mps, lookahead_point=target, lookahead_distance_m=ld)
