"""Deterministic invariant and boundary tests for geodetic_frame."""

from __future__ import annotations

import math
import pytest

from swarm_net.geodetic_frame import (
    WGS84_B_M,
    EcefPoint,
    EnuVector,
    GeodeticFrame,
    LlaPoint,
    ecef_chord_distance_m,
    ecef_to_enu,
    ecef_to_lla,
    enu_to_ecef,
    great_circle_distance_m,
    lla_to_ecef,
    wrap_lon_deg,
)


@pytest.mark.parametrize(
    ("lat", "lon", "alt"),
    [
        (0.0, 0.0, 0.0),
        (39.92077, 32.85411, 850.0),
        (-33.8688, 151.2093, 42.5),
        (64.1466, -21.9426, -15.0),
        (12.3456, 179.9999, 12000.0),
    ],
)
def test_lla_ecef_roundtrip_precision(lat: float, lon: float, alt: float) -> None:
    src = LlaPoint(lat_deg=lat, lon_deg=lon, alt_m=alt)
    dst = ecef_to_lla(lla_to_ecef(src))
    assert dst.lat_deg == pytest.approx(src.lat_deg, abs=1e-10)
    assert dst.lon_deg == pytest.approx(wrap_lon_deg(src.lon_deg), abs=1e-10)
    assert dst.alt_m == pytest.approx(src.alt_m, abs=1e-6)


def test_lla_enu_vec3_roundtrip_precision() -> None:
    origin = LlaPoint(lat_deg=41.0082, lon_deg=28.9784, alt_m=120.0)
    target = LlaPoint(lat_deg=41.0200, lon_deg=28.9900, alt_m=250.0)
    frame = GeodeticFrame(origin=origin)
    vec = frame.to_vec3(target)
    recovered = frame.vec3_to_lla(vec)
    assert recovered.lat_deg == pytest.approx(target.lat_deg, abs=1e-10)
    assert recovered.lon_deg == pytest.approx(target.lon_deg, abs=1e-10)
    assert recovered.alt_m == pytest.approx(target.alt_m, abs=1e-6)


@pytest.mark.parametrize("lat_deg", [90.0, -90.0])
def test_pole_lla_ecef_roundtrip(lat_deg: float) -> None:
    src = LlaPoint(lat_deg=lat_deg, lon_deg=45.0, alt_m=150.0)
    ecef = lla_to_ecef(src)
    assert math.hypot(ecef.x_m, ecef.y_m) < 1e-9
    dst = ecef_to_lla(ecef)
    assert dst.lat_deg == pytest.approx(lat_deg, abs=1e-12)
    assert dst.alt_m == pytest.approx(150.0, abs=1e-6)
    assert abs(ecef.z_m) == pytest.approx(WGS84_B_M + 150.0, abs=1e-6)


def test_equator_and_antimeridian_continuity() -> None:
    eq = lla_to_ecef(LlaPoint(lat_deg=0.0, lon_deg=0.0, alt_m=0.0))
    assert eq.z_m == pytest.approx(0.0, abs=1e-12)
    east = LlaPoint(lat_deg=15.0, lon_deg=180.0, alt_m=500.0)
    west = LlaPoint(lat_deg=15.0, lon_deg=-180.0, alt_m=500.0)
    assert ecef_chord_distance_m(east, west) == pytest.approx(0.0, abs=1e-8)
    assert great_circle_distance_m(east, west) == pytest.approx(0.0, abs=1e-8)
    assert wrap_lon_deg(180.0) == -180.0
    assert wrap_lon_deg(-180.0) == -180.0
    assert wrap_lon_deg(540.0) == -180.0


def test_altitude_monotonicity_in_ecef_and_enu() -> None:
    origin = LlaPoint(lat_deg=37.7749, lon_deg=-122.4194, alt_m=0.0)
    radii = [
        math.hypot(p.x_m, p.y_m, p.z_m)
        for p in (lla_to_ecef(LlaPoint(37.7749, -122.4194, alt)) for alt in (-100.0, 0.0, 500.0, 5000.0))
    ]
    assert radii == sorted(radii)
    assert len(set(radii)) == len(radii)
    ups = [
        ecef_to_enu(lla_to_ecef(LlaPoint(37.7749, -122.4194, alt)), origin).up_m
        for alt in (-100.0, 0.0, 500.0, 5000.0)
    ]
    assert ups == pytest.approx([-100.0, 0.0, 500.0, 5000.0], abs=1e-9)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_non_finite_and_invalid_bounds_rejected(bad: float) -> None:
    with pytest.raises(ValueError):
        LlaPoint(lat_deg=bad, lon_deg=0.0, alt_m=0.0)
    with pytest.raises(ValueError):
        EcefPoint(x_m=0.0, y_m=bad, z_m=0.0)
    with pytest.raises(ValueError):
        EnuVector(east_m=0.0, north_m=0.0, up_m=bad)
    with pytest.raises(ValueError):
        wrap_lon_deg(bad)
    with pytest.raises(ValueError):
        LlaPoint(lat_deg=90.1, lon_deg=0.0, alt_m=0.0)
    with pytest.raises(ValueError):
        great_circle_distance_m(LlaPoint(0.0, 0.0), LlaPoint(0.0, 1.0), radius_m=0.0)
