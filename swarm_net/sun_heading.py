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


@dataclass(frozen=True)
class SolarPosition:
    """True-horizon solar azimuth clockwise from North and elevation in degrees."""

    azimuth_deg: float
    elevation_deg: float
    declination_deg: float


@dataclass(frozen=True)
class SunObservation:
    """Body-frame sun angle measurement with optional roll and pitch in degrees."""

    body_azimuth_deg: float
    body_elevation_deg: float
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    weight: float = 1.0


@dataclass(frozen=True)
class SunHeadingEstimate:
    """Estimated True North heading and geometric validity diagnostics."""

    heading_deg: float
    confidence: float
    valid: bool
    reason: str
    solar_azimuth_deg: float
    solar_elevation_deg: float
    elevation_error_deg: float


def julian_date(utc_dt: datetime) -> float:
    """Convert a UTC (or naive treated as UTC) datetime to astronomical Julian Date."""
    dt = utc_dt.replace(tzinfo=timezone.utc) if utc_dt.tzinfo is None else utc_dt.astimezone(timezone.utc)
    return dt.timestamp() / 86400.0 + 2440587.5
