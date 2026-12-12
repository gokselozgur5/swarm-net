"""Unit tests for hexagonal grid converter and multi-UAV coverage planner."""

import math
import pytest

from swarm_net.hex_grid_coverage import (
    HexCoord,
    HexGridConfig,
    UavSensor,
    axial_to_cartesian,
    cartesian_to_axial,
    cube_distance,
    hex_disk,
    plan_uav_coverage,
)


def test_invalid_radius_and_sensor_guards() -> None:
    with pytest.raises(ValueError):
        HexGridConfig(0.0)
    with pytest.raises(ValueError):
        HexGridConfig(math.nan)
    cfg = HexGridConfig(10.0)
    with pytest.raises(ValueError):
        plan_uav_coverage([UavSensor(1, math.inf, 0.0, 5.0)], cfg)


def test_axial_cartesian_roundtrip_and_distance() -> None:
    cfg = HexGridConfig(10.0)
    orig = HexCoord(3, -2)
    x, y = axial_to_cartesian(orig, cfg)
    assert cartesian_to_axial(x, y, cfg) == orig
    assert cube_distance(HexCoord(0, 0), orig) == 3


def test_hex_disk_and_multi_uav_coverage() -> None:
    cfg = HexGridConfig(10.0)
    assert len(hex_disk(HexCoord(0, 0), 1)) == 7
    assert hex_disk(HexCoord(0, 0), -1) == []
    uavs = [
        UavSensor(1, 0.0, 0.0, 18.0),
        UavSensor(2, 0.0, 0.0, 18.0),
    ]
    assert len(plan_uav_coverage(uavs, cfg)) == 7


def test_cartesian_to_axial_rounds_half_away_from_zero() -> None:
    x = 0.75 / (math.sqrt(3) / 3.0)
    assert cartesian_to_axial(x, 0.75, HexGridConfig(1.0)) == HexCoord(1, 0)
