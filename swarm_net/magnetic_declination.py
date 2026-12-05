"""Geomagnetic declination, inclination, and heading conversion utilities."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GaussCoefficient:
    """Schmidt quasi-normalized spherical harmonic coefficient in nanotesla."""

    n: int
    m: int
    g_nt: float
    h_nt: float = 0.0
    g_dot_nt_yr: float = 0.0
    h_dot_nt_yr: float = 0.0


@dataclass(frozen=True)
class GeomagneticModel:
    """Spherical harmonic geomagnetic field model with linear secular variation."""

    epoch_year: float
    min_year: float
    max_year: float
    reference_radius_km: float
    coefficients: tuple[GaussCoefficient, ...]


@dataclass(frozen=True)
class MagneticFieldEstimate:
    """Estimated geomagnetic field vector, declination, and inclination."""

    declination_deg: float
    inclination_deg: float
    north_nt: float
    east_nt: float
    down_nt: float
    horizontal_nt: float
    total_nt: float
    year: float
    valid: bool
    reason: str
