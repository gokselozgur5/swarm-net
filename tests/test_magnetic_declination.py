"""Unit tests for geomagnetic declination, inclination, and heading conversions."""

import math
import pytest

from swarm_net.magnetic_declination import (
    DEFAULT_DIPOLE_MODEL, DeclinationCorrector, GaussCoefficient, GeomagneticModel,
    WGS84_A_KM, WGS84_F, estimate_declination_inclination, estimate_magnetic_field,
    geodetic_to_geocentric, magnetic_to_true_heading, schmidt_legendre,
    true_to_magnetic_heading, validate_geomagnetic_inputs, wrap_deg_180, wrap_deg_360,
)


def test_angle_wrappers_and_input_validation() -> None:
    assert wrap_deg_360(-30.0) == pytest.approx(330.0)
    assert wrap_deg_180(350.0) == pytest.approx(-10.0)
    with pytest.raises(ValueError):
        wrap_deg_360(float("nan"))
    validate_geomagnetic_inputs(39.9, 32.8, 1.0, 2025.0, DEFAULT_DIPOLE_MODEL)
    for args in [(91.0, 0.0, 0.0, 2025.0), (0.0, -181.0, 0.0, 2025.0), (0.0, 0.0, -60.0, 2025.0), (0.0, 0.0, 0.0, 2050.0)]:
        with pytest.raises(ValueError):
            validate_geomagnetic_inputs(*args, DEFAULT_DIPOLE_MODEL)
    bad_coeff = GeomagneticModel(2025.0, 2000.0, 2030.0, 6371.2, (GaussCoefficient(n=1, m=2, g_nt=1.0),))
    with pytest.raises(ValueError):
        validate_geomagnetic_inputs(0.0, 0.0, 0.0, 2025.0, bad_coeff)


def test_in_range_magnetic_wrap_stays_exact() -> None:
    assert wrap_deg_180(0.1) == 0.1
    assert wrap_deg_180(-0.1) == -0.1
    assert wrap_deg_180(180.0) == -180.0
    assert wrap_deg_180(-180.0) == -180.0
    assert wrap_deg_180(0.1 + 360.0) != 0.1


def test_longitude_rejects_outside_closed_180() -> None:
    for lon in (180.0, -180.0):
        validate_geomagnetic_inputs(0.0, lon, 0.0, 2025.0, DEFAULT_DIPOLE_MODEL)
    for lon in (180.1, 360.0, float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError):
            validate_geomagnetic_inputs(0.0, lon, 0.0, 2025.0, DEFAULT_DIPOLE_MODEL)


def test_wgs84_projection_and_schmidt_legendre() -> None:
    r_eq, colat_eq, psi_eq = geodetic_to_geocentric(0.0, 0.0)
    assert r_eq == pytest.approx(WGS84_A_KM, abs=1e-9)
    assert colat_eq == pytest.approx(0.5 * math.pi, abs=1e-9)
    assert psi_eq == pytest.approx(0.0, abs=1e-12)
    r_pole, colat_pole, _ = geodetic_to_geocentric(90.0, 0.0)
    assert r_pole == pytest.approx(WGS84_A_KM * (1.0 - WGS84_F), abs=1e-6)
    assert colat_pole == pytest.approx(0.0, abs=1e-12)
    _, _, psi_mid = geodetic_to_geocentric(45.0, 0.0)
    assert 0.002 < psi_mid < 0.005
    theta = 0.7
    p, dp = schmidt_legendre(3, theta)
    assert p[2][0] == pytest.approx(0.5 * (3.0 * math.cos(theta) ** 2 - 1.0))
    assert p[2][1] == pytest.approx(math.sqrt(3.0) * math.cos(theta) * math.sin(theta))
    assert p[3][1] == pytest.approx(math.sqrt(3.0 / 8.0) * math.sin(theta) * (5.0 * math.cos(theta) ** 2 - 1.0))
    assert dp[1][1] == pytest.approx(math.cos(theta))


def test_dipole_field_hemispheres_altitude_and_secular_drift() -> None:
    axial = GeomagneticModel(2025.0, 2000.0, 2030.0, 6371.2, (GaussCoefficient(1, 0, -30000.0),))
    eq = estimate_magnetic_field(0.0, 20.0, 0.0, 2025.0, axial)
    assert eq.valid and eq.declination_deg == pytest.approx(0.0, abs=1e-9)
    assert eq.inclination_deg == pytest.approx(0.0, abs=1e-9) and eq.north_nt > 29000.0
    north = estimate_magnetic_field(45.0, 0.0, 0.0, 2025.0, DEFAULT_DIPOLE_MODEL)
    south = estimate_magnetic_field(-45.0, 0.0, 0.0, 2025.0, DEFAULT_DIPOLE_MODEL)
    assert north.valid and north.inclination_deg > 50.0
    assert south.valid and south.inclination_deg < -50.0
    low = estimate_magnetic_field(0.0, 32.8, 0.0, 2025.0, DEFAULT_DIPOLE_MODEL)
    high = estimate_magnetic_field(0.0, 32.8, 500.0, 2025.0, DEFAULT_DIPOLE_MODEL)
    assert high.total_nt < low.total_nt
    r0, _, _ = geodetic_to_geocentric(0.0, 0.0)
    r1, _, _ = geodetic_to_geocentric(0.0, 500.0)
    assert high.total_nt / low.total_nt == pytest.approx((r0 / r1) ** 3, rel=1e-9)
    y2020 = estimate_magnetic_field(40.0, -75.0, 0.0, 2020.0)
    y2030 = estimate_magnetic_field(40.0, -75.0, 0.0, 2030.0)
    assert y2020.declination_deg != pytest.approx(y2030.declination_deg, abs=1e-3)


def test_geographic_poles_higher_degree_and_near_magnetic_pole_guard() -> None:
    quad = GeomagneticModel(
        2025.0, 2020.0, 2030.0, 6371.2,
        (GaussCoefficient(1, 0, -29400.0), GaussCoefficient(2, 1, 3000.0, -2500.0)),
    )
    npole = estimate_magnetic_field(90.0, 45.0, 0.0, 2025.0, quad, min_horizontal_nt=1.0)
    spole = estimate_magnetic_field(-90.0, 45.0, 0.0, 2025.0, quad, min_horizontal_nt=1.0)
    assert math.isfinite(npole.declination_deg) and math.isfinite(spole.inclination_deg)
    axial = GeomagneticModel(2025.0, 2000.0, 2030.0, 6371.2, (GaussCoefficient(1, 0, -30000.0),))
    near_pole = estimate_magnetic_field(89.95, 0.0, 0.0, 2025.0, axial, min_horizontal_nt=100.0)
    assert not near_pole.valid and near_pole.reason == "near_magnetic_pole"
    assert near_pole.horizontal_nt < 100.0 and near_pole.inclination_deg > 89.0


def test_heading_conversions_and_round_trip() -> None:
    assert magnetic_to_true_heading(350.0, 15.0) == pytest.approx(5.0)
    assert true_to_magnetic_heading(5.0, 15.0) == pytest.approx(350.0)
    assert magnetic_to_true_heading(10.0, -15.0) == pytest.approx(355.0)
    assert true_to_magnetic_heading(355.0, -15.0) == pytest.approx(10.0)
    decl, incl = estimate_declination_inclination(39.9, 32.8, 1.2, 2025.0)
    assert -180.0 <= decl < 180.0 and 30.0 < incl < 80.0
    axial = GeomagneticModel(2025.0, 2000.0, 2030.0, 6371.2, (GaussCoefficient(1, 0, -30000.0),))
    with pytest.raises(ValueError):
        estimate_declination_inclination(89.95, 0.0, 0.0, 2025.0, axial)


def test_declination_corrector_caching_and_invalidation() -> None:
    corr = DeclinationCorrector(cache_pos_tol_deg=0.05, cache_alt_tol_km=0.5, cache_year_tol=0.1)
    first = corr.field_at(10.0, 179.99, 0.2, 2025.0)
    antimeridian_hit = corr.field_at(10.01, -179.99, 0.3, 2025.02)
    assert antimeridian_hit is first
    far_miss = corr.field_at(11.0, 179.99, 0.2, 2025.0)
    assert far_miss is not first
    corr.invalidate()
    recomputed = corr.field_at(11.0, 179.99, 0.2, 2025.0)
    assert recomputed is not far_miss
    true_h = corr.to_true_heading(123.4, 39.9, 32.8, 0.5, 2025.0)
    assert corr.to_magnetic_heading(true_h, 39.9, 32.8, 0.5, 2025.0) == pytest.approx(123.4, abs=1e-9)
    with pytest.raises(ValueError):
        corr.field_at(90.02, 32.8, 0.5, 2025.0)


def test_wrap_deg_360_never_returns_upper_bound() -> None:
    assert wrap_deg_360(-1e-15) == 0.0
    assert 0.0 <= wrap_deg_360(-2.8e-14) < 360.0


def test_default_model_matches_wmm2025_reference_cities() -> None:
    reference_cities = [
        ("Istanbul", 41.0082, 28.9784, 5.99),
        ("London", 51.5074, -0.1278, 0.90),
        ("New York", 40.7128, -74.0060, -12.55),
        ("Tokyo", 35.6762, 139.6503, -7.87),
        ("Cape Town", -33.9249, 18.4241, -26.39),
    ]
    for city, lat, lon, expected_decl in reference_cities:
        decl, _ = estimate_declination_inclination(lat, lon, 0.0, 2025.0)
        assert decl == pytest.approx(expected_decl, abs=0.5), f"{city}: got {decl}"
    true_heading = DeclinationCorrector().to_true_heading(0.0, 41.0082, 28.9784, 0.0, 2025.0)
    assert true_heading == pytest.approx(5.99, abs=0.5)


def test_geodetic_to_geocentric_rejects_non_finite_latitude_and_altitude() -> None:
    radius, _, _ = geodetic_to_geocentric(0.0, 0.0)
    assert radius == 6378.137
    high, _, _ = geodetic_to_geocentric(0.0, 10_000.0)
    assert math.isfinite(high) and high > 6378.137
    for bad in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError):
            geodetic_to_geocentric(bad, 0.0)
        with pytest.raises(ValueError):
            geodetic_to_geocentric(0.0, bad)


def test_schmidt_legendre_rejects_non_finite_colatitude() -> None:
    p, _ = schmidt_legendre(1, math.pi / 2)
    assert p[1] == [6.123233995736766e-17, 1.0]
    for bad in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError):
            schmidt_legendre(1, bad)
