from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple

Vec3 = Tuple[float, float, float]


@dataclass(frozen=True)
class VioConfig:
    """Configuration for Visual-Inertial Odometry scale and drift fusion."""

    scale_alpha: float = 0.15
    drift_alpha: float = 0.10
    min_speed: float = 0.05
    min_scale: float = 0.1
    max_scale: float = 10.0


@dataclass(frozen=True)
class VioSample:
    """Unscaled visual odometry displacement and quality weight."""

    delta_pos: Vec3
    dt: float
    confidence: float = 1.0


@dataclass(frozen=True)
class ImuDelta:
    """Inertial velocity and displacement increment over dt."""

    delta_pos: Vec3
    velocity: Vec3
    dt: float


@dataclass(frozen=True)
class VioState:
    """Fused metric position, estimated visual scale, and drift bias."""

    position: Vec3
    scale: float
    drift_bias: Vec3
