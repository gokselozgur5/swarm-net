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
