"""Geomagnetic declination, inclination, and heading conversion utilities."""

from __future__ import annotations

from dataclasses import dataclass
from importlib.resources import files
import math
import os
from pathlib import Path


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

def load_wmm2025_model(cof_path: Path | None = None) -> GeomagneticModel:
    """Load the WMM2025 degree-12 coefficient table shipped inside this package."""
    if cof_path is None:
        located = files("swarm_net").joinpath("wmm2025.cof")
        located_path = os.fspath(located) if isinstance(located, os.PathLike) else None
        if not isinstance(located_path, str):
            raise TypeError("WMM coefficient table is not a filesystem path")
        cof_path = Path(located_path)
    lines = cof_path.read_text(encoding="ascii").splitlines()
    epoch = float(lines[0].split()[0])
    coeffs: list[GaussCoefficient] = []
    for line in lines[1:]:
        parts = line.split()
        if len(parts) < 6 or parts[0].startswith("9999"):
            continue
        coeffs.append(GaussCoefficient(
            n=int(parts[0]), m=int(parts[1]),
            g_nt=float(parts[2]), h_nt=float(parts[3]),
            g_dot_nt_yr=float(parts[4]), h_dot_nt_yr=float(parts[5]),
        ))
    return GeomagneticModel(
        epoch_year=epoch, min_year=1990.0, max_year=2035.0,
        reference_radius_km=6371.2, coefficients=tuple(coeffs),
    )


DEFAULT_WMM2025_MODEL = load_wmm2025_model()


def wrap_deg_360(angle_deg: float) -> float:
    """Wrap finite angle in degrees into [0, 360)."""
    if not math.isfinite(angle_deg):
        raise ValueError("angle_deg must be finite")
    wrapped = angle_deg % 360.0
    return 0.0 if wrapped == 360.0 else wrapped


def wrap_deg_180(angle_deg: float) -> float:
    """Wrap finite angle in degrees into [-180, 180)."""
    if -180.0 <= angle_deg < 180.0:
        return angle_deg
    return ((wrap_deg_360(angle_deg) + 180.0) % 360.0) - 180.0


def validate_geomagnetic_inputs(
    lat_deg: float, lon_deg: float, alt_km: float, year: float, model: GeomagneticModel,
) -> None:
    """Validate geodetic coordinates, decimal year, and geomagnetic model."""
    if not (math.isfinite(lat_deg) and -90.0 <= lat_deg <= 90.0):
        raise ValueError("lat_deg must be finite and in [-90, 90]")
    if not (math.isfinite(lon_deg) and -180.0 <= lon_deg <= 180.0):
        raise ValueError("lon_deg must be finite and in [-180, 180]")
    if not (math.isfinite(alt_km) and alt_km >= -50.0):
        raise ValueError("alt_km must be finite and >= -50.0")
    if not (math.isfinite(year) and model.min_year <= year <= model.max_year):
        raise ValueError("year must lie within [model.min_year, model.max_year]")
    if model.reference_radius_km <= 0.0 or not model.coefficients:
        raise ValueError("model must have positive reference_radius_km and coefficients")
    for coeff in model.coefficients:
        if coeff.n < 1 or not (0 <= coeff.m <= coeff.n):
            raise ValueError("GaussCoefficient must satisfy n >= 1 and 0 <= m <= n")


WGS84_A_KM = 6378.137
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def geodetic_to_geocentric(lat_deg: float, alt_km: float) -> tuple[float, float, float]:
    """Convert WGS-84 geodetic latitude and altitude to (r_km, colat_rad, psi_rad)."""
    if not math.isfinite(lat_deg) or not math.isfinite(alt_km):
        raise ValueError("lat_deg and alt_km must be finite")
    phi = math.radians(lat_deg)
    sin_p, cos_p = math.sin(phi), math.cos(phi)
    rn = WGS84_A_KM / math.sqrt(1.0 - WGS84_E2 * sin_p * sin_p)
    p = (rn + alt_km) * cos_p
    z = (rn * (1.0 - WGS84_E2) + alt_km) * sin_p
    r_km = math.hypot(p, z)
    phi_gc = math.atan2(z, p)
    return r_km, (0.5 * math.pi) - phi_gc, phi - phi_gc


def schmidt_legendre(max_n: int, colat_rad: float) -> tuple[list[list[float]], list[list[float]]]:
    """Compute Schmidt quasi-normalized P_n^m(cos theta) and dP_n^m/dtheta up to max_n."""
    if not math.isfinite(colat_rad):
        raise ValueError("colat_rad must be finite")
    c, s = math.cos(colat_rad), math.sin(colat_rad)
    p = [[0.0] * (n + 1) for n in range(max_n + 1)]
    dp = [[0.0] * (n + 1) for n in range(max_n + 1)]
    p[0][0] = 1.0
    p[1][0], dp[1][0] = c, -s
    p[1][1], dp[1][1] = s, c
    for n in range(2, max_n + 1):
        k_diag = math.sqrt((2.0 * n - 1.0) / (2.0 * n))
        p[n][n] = k_diag * s * p[n - 1][n - 1]
        dp[n][n] = k_diag * (c * p[n - 1][n - 1] + s * dp[n - 1][n - 1])
        k_sub = math.sqrt(2.0 * n - 1.0)
        p[n][n - 1] = k_sub * c * p[n - 1][n - 1]
        dp[n][n - 1] = k_sub * (-s * p[n - 1][n - 1] + c * dp[n - 1][n - 1])
        for m in range(n - 1):
            denom = math.sqrt(n * n - m * m)
            prev_k = math.sqrt((n - 1) * (n - 1) - m * m)
            p[n][m] = ((2 * n - 1) * c * p[n - 1][m] - prev_k * p[n - 2][m]) / denom
            dp[n][m] = ((2 * n - 1) * (c * dp[n - 1][m] - s * p[n - 1][m]) - prev_k * dp[n - 2][m]) / denom
    return p, dp


def estimate_magnetic_field(
    lat_deg: float, lon_deg: float, alt_km: float = 0.0, year: float = 2025.0,
    model: GeomagneticModel = DEFAULT_WMM2025_MODEL, min_horizontal_nt: float = 100.0,
) -> MagneticFieldEstimate:
    """Estimate geomagnetic field vector, declination, and inclination at (lat, lon, alt, year)."""
    validate_geomagnetic_inputs(lat_deg, lon_deg, alt_km, year, model)
    if not (math.isfinite(min_horizontal_nt) and min_horizontal_nt > 0.0):
        raise ValueError("min_horizontal_nt must be finite and positive")
    r_km, colat_rad, psi_rad = geodetic_to_geocentric(lat_deg, alt_km)
    p, dp = schmidt_legendre(max(c.n for c in model.coefficients), colat_rad)
    sin_t, cos_t, lon_rad = math.sin(colat_rad), math.cos(colat_rad), math.radians(lon_deg)
    dt, a_over_r = year - model.epoch_year, model.reference_radius_km / r_km
    bx_gc = by_gc = bz_gc = 0.0
    for c in model.coefficients:
        scale = a_over_r ** (c.n + 2)
        g, h = c.g_nt + c.g_dot_nt_yr * dt, c.h_nt + c.h_dot_nt_yr * dt
        cos_ml, sin_ml = math.cos(c.m * lon_rad), math.sin(c.m * lon_rad)
        gh_cos, gh_sin = g * cos_ml + h * sin_ml, g * sin_ml - h * cos_ml
        bx_gc += scale * gh_cos * dp[c.n][c.m]
        bz_gc -= (c.n + 1) * scale * gh_cos * p[c.n][c.m]
        if c.m > 0:
            p_sin = (p[c.n][c.m] / sin_t) if abs(sin_t) > 1e-10 else (dp[c.n][c.m] / cos_t)
            by_gc += scale * c.m * gh_sin * p_sin
    north_nt = bx_gc * math.cos(psi_rad) + bz_gc * math.sin(psi_rad)
    down_nt = -bx_gc * math.sin(psi_rad) + bz_gc * math.cos(psi_rad)
    horiz_nt = math.hypot(north_nt, by_gc)
    total_nt = math.hypot(horiz_nt, down_nt)
    decl = 0.0 if horiz_nt <= 1e-9 else wrap_deg_180(math.degrees(math.atan2(by_gc, north_nt)))
    incl = 0.0 if total_nt <= 1e-9 else math.degrees(math.atan2(down_nt, horiz_nt))
    valid = horiz_nt >= min_horizontal_nt
    return MagneticFieldEstimate(
        declination_deg=decl, inclination_deg=incl, north_nt=north_nt, east_nt=by_gc,
        down_nt=down_nt, horizontal_nt=horiz_nt, total_nt=total_nt, year=year,
        valid=valid, reason="ok" if valid else "near_magnetic_pole",
    )


def magnetic_to_true_heading(magnetic_heading_deg: float, declination_deg: float) -> float:
    """Convert magnetic heading in degrees to True North heading in [0, 360)."""
    return wrap_deg_360(magnetic_heading_deg + wrap_deg_180(declination_deg))


def true_to_magnetic_heading(true_heading_deg: float, declination_deg: float) -> float:
    """Convert True North heading in degrees to magnetic heading in [0, 360)."""
    return wrap_deg_360(true_heading_deg - wrap_deg_180(declination_deg))


def estimate_declination_inclination(
    lat_deg: float, lon_deg: float, alt_km: float = 0.0, year: float = 2025.0,
    model: GeomagneticModel = DEFAULT_WMM2025_MODEL,
) -> tuple[float, float]:
    """Return (declination_deg, inclination_deg) or raise ValueError near magnetic pole."""
    est = estimate_magnetic_field(lat_deg, lon_deg, alt_km, year, model)
    if not est.valid:
        raise ValueError(f"Geomagnetic declination unreliable: {est.reason}")
    return est.declination_deg, est.inclination_deg


class DeclinationCorrector:
    """Cached position-aware converter between magnetic and true headings."""

    def __init__(
        self, model: GeomagneticModel = DEFAULT_WMM2025_MODEL, min_horizontal_nt: float = 100.0,
        cache_pos_tol_deg: float = 0.05, cache_alt_tol_km: float = 0.5, cache_year_tol: float = 0.1,
    ) -> None:
        if any(not math.isfinite(v) or v < 0.0 for v in (cache_pos_tol_deg, cache_alt_tol_km, cache_year_tol)):
            raise ValueError("cache tolerances must be finite and non-negative")
        self._model, self._min_h = model, min_horizontal_nt
        self._tols = (cache_pos_tol_deg, cache_alt_tol_km, cache_year_tol)
        self._cached: tuple[float, float, float, float, MagneticFieldEstimate] | None = None

    def invalidate(self) -> None:
        """Clear any cached geomagnetic field estimate."""
        self._cached = None

    def field_at(self, lat_deg: float, lon_deg: float, alt_km: float = 0.0, year: float = 2025.0) -> MagneticFieldEstimate:
        """Return cached or freshly estimated geomagnetic field for (lat, lon, alt, year)."""
        validate_geomagnetic_inputs(lat_deg, lon_deg, alt_km, year, self._model)
        if self._cached is not None:
            c_lat, c_lon, c_alt, c_yr, est = self._cached
            d_lon = abs(wrap_deg_180(lon_deg - c_lon))
            if abs(lat_deg - c_lat) <= self._tols[0] and d_lon <= self._tols[0] and abs(alt_km - c_alt) <= self._tols[1] and abs(year - c_yr) <= self._tols[2]:
                return est
        est = estimate_magnetic_field(lat_deg, lon_deg, alt_km, year, self._model, self._min_h)
        self._cached = (lat_deg, lon_deg, alt_km, year, est)
        return est

    def _valid_declination(self, lat_deg: float, lon_deg: float, alt_km: float, year: float) -> float:
        est = self.field_at(lat_deg, lon_deg, alt_km, year)
        if not est.valid:
            raise ValueError(f"Magnetic heading unreliable: {est.reason}")
        return est.declination_deg

    def to_true_heading(
        self, magnetic_heading_deg: float, lat_deg: float, lon_deg: float, alt_km: float = 0.0, year: float = 2025.0,
    ) -> float:
        """Convert magnetic heading to True North heading at (lat, lon, alt, year)."""
        return magnetic_to_true_heading(magnetic_heading_deg, self._valid_declination(lat_deg, lon_deg, alt_km, year))

    def to_magnetic_heading(
        self, true_heading_deg: float, lat_deg: float, lon_deg: float, alt_km: float = 0.0, year: float = 2025.0,
    ) -> float:
        """Convert True North heading to magnetic heading at (lat, lon, alt, year)."""
        return true_to_magnetic_heading(true_heading_deg, self._valid_declination(lat_deg, lon_deg, alt_km, year))
