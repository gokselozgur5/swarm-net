"""Unit tests for WGS84 LLA, ECEF, and local ENU coordinate conversions."""

import math
import pytest

from swarm_net.geodetic_frame import (
    WGS84_A_M,
    WGS84_B_M,
    EcefPoint,
    EnuVector,
    GeodeticFrame,
    LlaPoint,
    ecef_chord_distance_m,
    ecef_to_lla,
    enu_to_lla,
    great_circle_distance_m,
    lla_to_ecef,
    lla_to_enu,
    prime_vertical_radius,
    wrap_lon_deg,
)
from swarm_net.models import Vec3


def test_lla_point_matches_rust_bounds() -> None:
    LlaPoint(0.0, 180.0, 0.0)
    LlaPoint(0.0, -180.0, 0.0)
    LlaPoint(0.0, 0.0, -100_000.0)
    LlaPoint(0.0, 0.0, 100_000_000.0)
    for lon, alt in (
        (180.1, 0.0),
        (-180.1, 0.0),
        (0.0, -200_000.0),
        (0.0, 100_000_001.0),
    ):
        with pytest.raises(ValueError):
            LlaPoint(0.0, lon, alt)
    with pytest.raises(ValueError):
        LlaPoint(0.0, math.nan, 0.0)
    with pytest.raises(ValueError):
        LlaPoint(0.0, 0.0, math.inf)


def test_wrap_lon_deg_keeps_positive_antimeridian() -> None:
    assert wrap_lon_deg(180.0) == 180.0
    assert wrap_lon_deg(-180.0) == -180.0
    assert wrap_lon_deg(181.0) == -179.0


def test_in_range_geodetic_lon_stays_exact() -> None:
    assert wrap_lon_deg(0.1) == 0.1
    assert wrap_lon_deg(-0.1) == -0.1
    assert wrap_lon_deg(180.0) == 180.0
    assert wrap_lon_deg(-180.0) == -180.0
    assert wrap_lon_deg(0.1 + 360.0) != 0.1


def test_coordinate_validation() -> None:
    with pytest.raises(ValueError):
        LlaPoint(90.1, 0.0, 0.0)
    with pytest.raises(ValueError):
        LlaPoint(0.0, math.nan, 0.0)
    with pytest.raises(ValueError):
        EcefPoint(math.inf, 0.0, 0.0)
    with pytest.raises(ValueError):
        EnuVector(0.0, -math.inf, 0.0)
    with pytest.raises(ValueError):
        great_circle_distance_m(LlaPoint(0.0, 0.0), LlaPoint(0.0, 1.0), radius_m=0.0)


def test_lla_ecef_reference_and_round_trip() -> None:
    eq0 = lla_to_ecef(LlaPoint(0.0, 0.0, 0.0))
    assert (eq0.x_m, eq0.y_m, eq0.z_m) == pytest.approx((WGS84_A_M, 0.0, 0.0), abs=1e-6)
    pole = lla_to_ecef(LlaPoint(90.0, 45.0, 100.0))
    assert (pole.x_m, pole.y_m, pole.z_m) == pytest.approx((0.0, 0.0, WGS84_B_M + 100.0), abs=1e-6)
    assert ecef_to_lla(pole).alt_m == pytest.approx(100.0, abs=1e-6)
    for pt in (LlaPoint(39.92, 32.85, 850.0), LlaPoint(-89.999, -179.999, 50000.0), LlaPoint(0.0, -90.0, -25.0)):
        back = ecef_to_lla(lla_to_ecef(pt))
        assert (back.lat_deg, back.lon_deg, back.alt_m) == pytest.approx((pt.lat_deg, pt.lon_deg, pt.alt_m), abs=1e-6)


def test_enu_conversions_and_geodetic_frame() -> None:
    origin = LlaPoint(39.9208, 32.8541, 850.0)
    origin_enu = lla_to_enu(origin, origin)
    assert (origin_enu.east_m, origin_enu.north_m, origin_enu.up_m) == pytest.approx((0.0, 0.0, 0.0), abs=1e-7)

    target = LlaPoint(39.9250, 32.8600, 910.0)
    enu = lla_to_enu(target, origin)
    assert enu.east_m > 0.0 and enu.north_m > 0.0 and enu.up_m > 50.0
    back = enu_to_lla(enu, origin)
    assert (back.lat_deg, back.lon_deg, back.alt_m) == pytest.approx((target.lat_deg, target.lon_deg, target.alt_m), abs=1e-6)

    frame = GeodeticFrame(origin=origin)
    vec = frame.to_vec3(target)
    assert isinstance(vec, Vec3)
    assert (vec.x, vec.y, vec.z) == pytest.approx((enu.east_m, enu.north_m, enu.up_m), abs=1e-9)
    via_vec = frame.vec3_to_lla(vec)
    assert (via_vec.lat_deg, via_vec.lon_deg, via_vec.alt_m) == pytest.approx((target.lat_deg, target.lon_deg, target.alt_m), abs=1e-6)


def test_great_circle_and_chord_distances() -> None:
    a = LlaPoint(0.0, 0.0, 0.0)
    b = LlaPoint(0.0, 1.0, 0.0)
    assert great_circle_distance_m(a, a) == pytest.approx(0.0, abs=1e-9)
    assert ecef_chord_distance_m(a, a) == pytest.approx(0.0, abs=1e-9)
    gc_mean = great_circle_distance_m(a, b)
    gc_eq = great_circle_distance_m(a, b, radius_m=WGS84_A_M)
    chord = ecef_chord_distance_m(a, b)
    assert 111_000.0 < gc_mean < 111_300.0
    assert 111_300.0 < chord < gc_eq < 111_400.0
    antipodal = LlaPoint(0.0, 180.0, 0.0)
    assert ecef_chord_distance_m(a, antipodal) == pytest.approx(2.0 * WGS84_A_M, abs=1e-5)


def test_prime_vertical_radius_rejects_non_finite_latitude() -> None:
    assert prime_vertical_radius(0.0) == WGS84_A_M
    with pytest.raises(ValueError):
        prime_vertical_radius(math.nan)
    with pytest.raises(ValueError):
        prime_vertical_radius(math.inf)
