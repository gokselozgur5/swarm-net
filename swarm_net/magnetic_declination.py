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


DEFAULT_DIPOLE_MODEL = GeomagneticModel(
    epoch_year=2025.0,
    min_year=1990.0,
    max_year=2035.0,
    reference_radius_km=6371.2,
    coefficients=(
        GaussCoefficient(n=1, m=0, g_nt=-29400.0, g_dot_nt_yr=6.0),
        GaussCoefficient(n=1, m=1, g_nt=-1450.0, h_nt=4650.0, g_dot_nt_yr=7.0, h_dot_nt_yr=-25.0),
    ),
)


def wrap_deg_360(angle_deg: float) -> float:
    """Wrap finite angle in degrees into [0, 360)."""
    if not math.isfinite(angle_deg):
        raise ValueError("angle_deg must be finite")
    return angle_deg % 360.0


def wrap_deg_180(angle_deg: float) -> float:
    """Wrap finite angle in degrees into [-180, 180)."""
    return ((wrap_deg_360(angle_deg) + 180.0) % 360.0) - 180.0


def validate_geomagnetic_inputs(
    lat_deg: float, lon_deg: float, alt_km: float, year: float, model: GeomagneticModel,
) -> None:
    """Validate geodetic coordinates, decimal year, and geomagnetic model."""
    if not (math.isfinite(lat_deg) and -90.0 <= lat_deg <= 90.0):
        raise ValueError("lat_deg must be finite and in [-90, 90]")
    if not (math.isfinite(lon_deg) and -180.0 <= lon_deg <= 360.0):
        raise ValueError("lon_deg must be finite and in [-180, 360]")
    if not (math.isfinite(alt_km) and alt_km >= -50.0):
        raise ValueError("alt_km must be finite and >= -50.0")
    if not (math.isfinite(year) and model.min_year <= year <= model.max_year):
        raise ValueError("year must lie within [model.min_year, model.max_year]")
    if model.reference_radius_km <= 0.0 or not model.coefficients:
        raise ValueError("model must have positive reference_radius_km and coefficients")
    for coeff in model.coefficients:
        if coeff.n < 1 or not (0 <= coeff.m <= coeff.n):
            raise ValueError("GaussCoefficient must satisfy n >= 1 and 0 <= m <= n")
