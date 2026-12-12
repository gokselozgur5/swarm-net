"""UWB inter-drone Two-Way Ranging (TWR) and 3D trilateration."""

from dataclasses import dataclass
import math
from typing import Optional

from swarm_net.models import Vec3

SPEED_OF_LIGHT_MPS = 299_792_458.0


@dataclass(frozen=True)
class UWBConfig:
    """Configuration for UWB ranging and trilateration."""

    speed_of_light: float = SPEED_OF_LIGHT_MPS
    max_range_m: float = 150.0
    min_anchors: int = 4


@dataclass(frozen=True)
class TWRMeasurement:
    """Asymmetric Double-Sided Two-Way Ranging (DS-TWR) timestamps."""

    anchor_id: str
    anchor_pos: Vec3
    t_round1: float
    t_reply1: float
    t_round2: float
    t_reply2: float


@dataclass(frozen=True)
class RangingResult:
    """Estimated 3D position and fit residual from trilateration."""

    position: Vec3
    residual_m: float
    anchors_used: int


def compute_ds_twr_tof(
    t_round1: float,
    t_reply1: float,
    t_round2: float,
    t_reply2: float,
) -> float:
    """Compute time-of-flight using asymmetric DS-TWR formula."""
    if not all(math.isfinite(t) and t >= 0.0 for t in (t_round1, t_reply1, t_round2, t_reply2)):
        raise ValueError("TWR durations must be finite and non-negative")
    denom = t_round1 + t_round2 + t_reply1 + t_reply2
    if denom <= 0.0:
        raise ValueError("Total TWR duration must be positive")
    tof = (t_round1 * t_round2 - t_reply1 * t_reply2) / denom
    return max(0.0, tof)


def estimate_distance(
    measurement: TWRMeasurement,
    config: Optional[UWBConfig] = None,
) -> float:
    """Convert a DS-TWR measurement into distance in meters."""
    cfg = config or UWBConfig()
    tof = compute_ds_twr_tof(
        measurement.t_round1,
        measurement.t_reply1,
        measurement.t_round2,
        measurement.t_reply2,
    )
    if not math.isfinite(cfg.max_range_m):
        raise ValueError("max_range_m must be finite")
    if not math.isfinite(cfg.speed_of_light):
        raise ValueError("speed_of_light must be finite")
    return min(tof * cfg.speed_of_light, cfg.max_range_m)


def _solve_3x3(mat: list[list[float]], rhs: list[float]) -> Optional[tuple[float, float, float]]:
    """Solve a 3x3 linear system via partial-pivoting Gaussian elimination."""
    a = [row[:] + [rhs[i]] for i, row in enumerate(mat)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(a[r][col]))
        if abs(a[piv][col]) < 1e-9:
            return None
        a[col], a[piv] = a[piv], a[col]
        for r in range(col + 1, 3):
            fac = a[r][col] / a[col][col]
            for c in range(col, 4):
                a[r][c] -= fac * a[col][c]
    x = [0.0, 0.0, 0.0]
    for r in range(2, -1, -1):
        x[r] = (a[r][3] - sum(a[r][c] * x[c] for c in range(r + 1, 3))) / a[r][r]
    return (x[0], x[1], x[2])


def trilaterate_3d(anchors: list[tuple[Vec3, float]]) -> Optional[RangingResult]:
    """Estimate 3D position from (anchor_pos, distance_m) pairs via least squares."""
    if len(anchors) < 4:
        return None
    for p, d in anchors:
        if not (math.isfinite(d) and d >= 0.0 and math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)):
            return None
    p0, d0 = anchors[0]
    ata = [[0.0, 0.0, 0.0] for _ in range(3)]
    atb = [0.0, 0.0, 0.0]
    for pi, di in anchors[1:]:
        row = [2.0 * (pi.x - p0.x), 2.0 * (pi.y - p0.y), 2.0 * (pi.z - p0.z)]
        bi = (d0**2 - di**2) + (pi.x**2 - p0.x**2) + (pi.y**2 - p0.y**2) + (pi.z**2 - p0.z**2)
        for r in range(3):
            atb[r] += row[r] * bi
            for c in range(3):
                ata[r][c] += row[r] * row[c]
    sol = _solve_3x3(ata, atb)
    if sol is None:
        return None
    est = Vec3(sol[0], sol[1], sol[2])
    rms = math.sqrt(sum((est.distance_to(p) - d) ** 2 for p, d in anchors) / len(anchors))
    return RangingResult(position=est, residual_m=rms, anchors_used=len(anchors))
