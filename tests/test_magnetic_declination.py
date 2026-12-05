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
    low = estimate_magnetic_field(0.0, 32.8, 0.0, 2025.0)
    high = estimate_magnetic_field(0.0, 32.8, 500.0, 2025.0)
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
