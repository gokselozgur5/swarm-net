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


def compute_solar_position(lat_deg: float, lon_deg: float, utc_dt: datetime) -> SolarPosition:
    """Compute True North solar azimuth and elevation via Meeus solar ephemeris."""
    if not (math.isfinite(lat_deg) and -90.0 <= lat_deg <= 90.0):
        raise ValueError("lat_deg must be finite and in [-90, 90]")
    if not (math.isfinite(lon_deg) and -180.0 <= lon_deg <= 360.0):
        raise ValueError("lon_deg must be finite and in [-180, 360]")
    days_j2000 = julian_date(utc_dt) - 2451545.0
    t_jc = days_j2000 / 36525.0
    mean_lon = (280.46646 + t_jc * (36000.76983 + 0.0003032 * t_jc)) % 360.0
    anom_rad = math.radians((357.52911 + t_jc * (35999.05029 - 0.0001537 * t_jc)) % 360.0)
    eq_center = (
        (1.914602 - t_jc * (0.004817 + 0.000014 * t_jc)) * math.sin(anom_rad)
        + (0.019993 - 0.000101 * t_jc) * math.sin(2.0 * anom_rad)
        + 0.000289 * math.sin(3.0 * anom_rad)
    )
    omega_rad = math.radians(125.04 - 1934.136 * t_jc)
    app_lon = math.radians(mean_lon + eq_center - 0.00569 - 0.00478 * math.sin(omega_rad))
    obliq = math.radians(23.439291 - 0.0130042 * t_jc + 0.00256 * math.cos(omega_rad))
    decl = math.asin(math.sin(obliq) * math.sin(app_lon))
    ra_rad = math.atan2(math.cos(obliq) * math.sin(app_lon), math.cos(app_lon))
    gmst = (280.46061837 + 360.98564736629 * days_j2000 + 0.000387933 * t_jc**2 - t_jc**3 / 38710000.0) % 360.0
    ha_rad = math.radians(gmst + lon_deg) - ra_rad
    lat_rad = math.radians(lat_deg)
    sin_el = max(-1.0, min(1.0, math.sin(lat_rad) * math.sin(decl) + math.cos(lat_rad) * math.cos(decl) * math.cos(ha_rad)))
    east = -math.cos(decl) * math.sin(ha_rad)
    north = math.sin(decl) * math.cos(lat_rad) - math.cos(decl) * math.sin(lat_rad) * math.cos(ha_rad)
    return SolarPosition(
        azimuth_deg=wrap_deg_360(math.degrees(math.atan2(east, north))),
        elevation_deg=math.degrees(math.asin(sin_el)),
        declination_deg=math.degrees(decl),
    )
