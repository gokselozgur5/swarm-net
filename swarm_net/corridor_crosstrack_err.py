"""3D waypoint-segment signed cross-track error and corridor breach detector."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Point3D:
    x: float
    y: float
    z: float


@dataclass(frozen=True)
class CorridorConfig:
    max_horizontal_m: float
    max_vertical_m: float


@dataclass(frozen=True)
class CrossTrackResult:
    along_track_ratio: float
    horizontal_cte_m: float
    vertical_cte_m: float
    breach: bool


def _validate_point(p: Point3D) -> None:
    if not (math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)):
        raise ValueError("point coordinates must be finite")


def evaluate_corridor(
    pos: Point3D, a: Point3D, b: Point3D, cfg: CorridorConfig
) -> CrossTrackResult:
    """Evaluate 3D signed cross-track error and corridor breach against segment a -> b."""
    _validate_point(pos)
    _validate_point(a)
    _validate_point(b)
    if not (math.isfinite(cfg.max_horizontal_m) and math.isfinite(cfg.max_vertical_m)):
        raise ValueError("corridor limits must be finite")
    if cfg.max_horizontal_m <= 0.0 or cfg.max_vertical_m <= 0.0:
        raise ValueError("corridor limits must be positive")

    dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
    seg_len_sq = dx * dx + dy * dy + dz * dz
    if seg_len_sq <= 1e-18:
        raise ValueError("segment length must be non-zero")

    t = ((pos.x - a.x) * dx + (pos.y - a.y) * dy + (pos.z - a.z) * dz) / seg_len_sq
    ratio = max(0.0, min(1.0, t))
    cx, cy, cz = a.x + ratio * dx, a.y + ratio * dy, a.z + ratio * dz
    ex, ey, ez = pos.x - cx, pos.y - cy, pos.z - cz

    h_len = math.hypot(dx, dy)
    if 0.0 < h_len <= 1e-12:
        raise ValueError("horizontal span must exceed 1e-12")
    h_cte = (dx * ey - dy * ex) / h_len if h_len > 1e-12 else math.hypot(ex, ey)
    breach = abs(h_cte) > cfg.max_horizontal_m or abs(ez) > cfg.max_vertical_m
    return CrossTrackResult(ratio, h_cte, ez, breach)
