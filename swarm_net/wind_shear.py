"""3D wind shear and gust alert estimation."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from math import hypot
from typing import Sequence


class ShearAlertLevel(str, Enum):
    """Alert severity for 3D wind shear and gust conditions."""

    NONE = "none"
    MODERATE = "moderate"
    SEVERE = "severe"
    EXTREME = "extreme"


@dataclass(frozen=True)
class WindSample3D:
    """Single 3D wind velocity sample at a given altitude and time."""

    vx: float
    vy: float
    vz: float
    altitude_m: float
    timestamp_s: float


@dataclass(frozen=True)
class ShearThresholds:
    """Thresholds for vertical shear (1/s) and horizontal gust delta (m/s)."""

    moderate_shear_s: float = 0.05
    severe_shear_s: float = 0.10
    extreme_shear_s: float = 0.18
    gust_delta_mps: float = 6.0


@dataclass(frozen=True)
class WindShearReport:
    """Estimated wind shear metrics and resulting alert level."""

    vertical_shear_s: float
    gust_delta_mps: float
    alert_level: ShearAlertLevel


def compute_vertical_shear(samples: Sequence[WindSample3D]) -> float:
    """Return peak 3D vertical wind shear magnitude in 1/s across altitude pairs."""
    if len(samples) < 2:
        return 0.0
    ordered = sorted(samples, key=lambda s: s.altitude_m)
    peak_shear = 0.0
    for prev, curr in zip(ordered, ordered[1:]):
        dz = curr.altitude_m - prev.altitude_m
        if dz < 1e-6:
            continue
        dv = hypot(curr.vx - prev.vx, curr.vy - prev.vy, curr.vz - prev.vz)
        shear = dv / dz
        if shear > peak_shear:
            peak_shear = shear
    return peak_shear


def compute_horizontal_gust_delta(samples: Sequence[WindSample3D]) -> float:
    """Return horizontal wind speed spread (max - min) in m/s."""
    if len(samples) < 2:
        return 0.0
    speeds = [hypot(s.vx, s.vy) for s in samples]
    return max(speeds) - min(speeds)
