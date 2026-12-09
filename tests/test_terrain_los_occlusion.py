"""Unit tests for swarm_net.terrain_los_occlusion."""

import math
import pytest

from swarm_net.terrain_los_occlusion import (
    Point3,
    TerrainLosConfig,
    check_terrain_los,
)


def test_clear_flat_terrain() -> None:
    a = Point3(0.0, 0.0, 50.0)
    b = Point3(1000.0, 0.0, 50.0)
    res = check_terrain_los(a, b, [0.0, 0.0, 0.0])
    assert res.clear is True
    assert res.min_clearance_m > 49.0
    assert res.max_obstruction_m == 0.0


def test_occluded_by_ridge() -> None:
    a = Point3(0.0, 0.0, 50.0)
    b = Point3(1000.0, 0.0, 50.0)
    res = check_terrain_los(a, b, [0.0, 70.0, 0.0])
    assert res.clear is False
    assert res.max_obstruction_m >= 20.0
    assert math.isclose(res.worst_fraction, 0.5)


def test_fresnel_zone_violation() -> None:
    a = Point3(0.0, 0.0, 50.0)
    b = Point3(1000.0, 0.0, 50.0)
    res = check_terrain_los(a, b, [0.0, 49.0, 0.0])
    assert res.clear is False
    assert res.min_clearance_m > 0.0
    assert res.worst_fresnel_clearance_m < 0.0


def test_coincident_horizontal_points() -> None:
    a = Point3(10.0, 20.0, 30.0)
    b = Point3(10.0, 20.0, 25.0)
    res = check_terrain_los(a, b, [10.0, 20.0])
    assert res.clear is True
    assert math.isclose(res.min_clearance_m, 5.0)


def test_rejects_invalid_inputs() -> None:
    a_nan = Point3(math.nan, 0.0, 10.0)
    b = Point3(10.0, 0.0, 10.0)
    with pytest.raises(ValueError):
        check_terrain_los(a_nan, b, [0.0])
    with pytest.raises(ValueError):
        check_terrain_los(Point3(0.0, 0.0, 10.0), b, [])
    with pytest.raises(ValueError):
        check_terrain_los(
            Point3(0.0, 0.0, 10.0),
            b,
            [0.0],
            TerrainLosConfig(wavelength_m=0.0),
        )
