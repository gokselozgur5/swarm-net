"""3D local terrain plane normal and landing-tilt hazard classifier."""

from dataclasses import dataclass
import math
from typing import Sequence, Tuple


@dataclass(frozen=True)
class GroundSample:
    x: float
    y: float
    z: float


@dataclass(frozen=True)
class SlopeHazardConfig:
    max_safe_tilt_deg: float = 15.0
    min_normal_norm: float = 1e-6


@dataclass(frozen=True)
class SlopeHazardResult:
    normal: Tuple[float, float, float]
    tilt_deg: float
    is_hazard: bool


def classify_slope_hazard(
    samples: Sequence[GroundSample],
    config: SlopeHazardConfig = SlopeHazardConfig(),
) -> SlopeHazardResult:
    """Classify landing-tilt hazard from 3 or more 3D ground elevation samples."""
    if len(samples) < 3:
        raise ValueError("at least 3 ground samples are required")
    if not math.isfinite(config.max_safe_tilt_deg) or not (0.0 <= config.max_safe_tilt_deg <= 90.0):
        raise ValueError("max_safe_tilt_deg must be finite and in [0, 90]")
    if not math.isfinite(config.min_normal_norm) or config.min_normal_norm <= 0.0:
        raise ValueError("min_normal_norm must be finite and > 0")
    for s in samples:
        if not (math.isfinite(s.x) and math.isfinite(s.y) and math.isfinite(s.z)):
            raise ValueError("ground sample coordinates must be finite")
    p0 = samples[0]
    ax = ay = az = 0.0
    for a, b in zip(samples[1:], samples[2:]):
        ux, uy, uz = a.x - p0.x, a.y - p0.y, a.z - p0.z
        vx, vy, vz = b.x - p0.x, b.y - p0.y, b.z - p0.z
        cx, cy, cz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        sign = -1.0 if cz < 0.0 else 1.0
        ax, ay, az = ax + sign * cx, ay + sign * cy, az + sign * cz
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if not math.isfinite(norm) or norm < config.min_normal_norm:
        raise ValueError("degenerate or collinear ground samples")
    normal = (ax / norm, ay / norm, az / norm)
    tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, normal[2]))))
    return SlopeHazardResult(normal=normal, tilt_deg=tilt_deg, is_hazard=tilt_deg > config.max_safe_tilt_deg)
