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
