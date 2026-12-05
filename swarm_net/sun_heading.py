"""Celestial sun-compass True North heading estimator for UAV navigation."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import math
from typing import Sequence


def wrap_deg_360(angle_deg: float) -> float:
    """Wrap angle in degrees into [0, 360)."""
    return angle_deg % 360.0


def wrap_deg_180(angle_deg: float) -> float:
    """Wrap angle in degrees into [-180, 180)."""
    return ((angle_deg + 180.0) % 360.0) - 180.0


@dataclass(frozen=True)
class SunCompassConfig:
    """Thresholds for solar horizon, zenith conditioning, and elevation residual."""

    min_elevation_deg: float = 2.0
    max_elevation_deg: float = 85.0
    max_elevation_error_deg: float = 10.0


def validate_sun_compass_config(cfg: SunCompassConfig) -> None:
    """Validate solar compass threshold parameters."""
    if not (-5.0 <= cfg.min_elevation_deg < cfg.max_elevation_deg <= 89.9):
        raise ValueError("Require -5.0 <= min_elevation_deg < max_elevation_deg <= 89.9")
    if cfg.max_elevation_error_deg <= 0.0:
        raise ValueError("max_elevation_error_deg must be positive")
