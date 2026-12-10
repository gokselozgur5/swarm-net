"""Unit tests for 3D waypoint acceptance-radius checker."""

import pytest

from swarm_net.waypoint_radius_check import (
    RadiusMode,
    WaypointRadiusChecker,
    WaypointRadiusConfig,
    WaypointStatus,
)


def test_rejects_invalid_config() -> None:
    with pytest.raises(ValueError):
        WaypointRadiusConfig(horizontal_radius_m=0.0).validate()
    with pytest.raises(ValueError):
        WaypointRadiusConfig(dwell_time_s=-1.0).validate()


def test_cylindrical_dwell_and_reach() -> None:
    cfg = WaypointRadiusConfig(mode=RadiusMode.CYLINDRICAL, horizontal_radius_m=5.0, vertical_radius_m=2.0, dwell_time_s=2.0)
    chk = WaypointRadiusChecker(cfg)
    assert chk.update((10.0, 0.0, 0.0), (0.0, 0.0, 0.0), dt_s=1.0) == WaypointStatus.APPROACHING
    assert chk.update((1.0, 1.0, 1.5), (0.0, 0.0, 0.0), dt_s=1.0) == WaypointStatus.DWELLING
    assert chk.update((1.0, 1.0, 1.5), (0.0, 0.0, 0.0), dt_s=1.0) == WaypointStatus.REACHED


def test_spherical_overshoot_detection() -> None:
    cfg = WaypointRadiusConfig(mode=RadiusMode.SPHERICAL, horizontal_radius_m=2.0, vertical_radius_m=2.0, dwell_time_s=0.0)
    chk = WaypointRadiusChecker(cfg)
    assert chk.update((15.0, 0.0, 0.0), (10.0, 0.0, 0.0), prev_wp=(0.0, 0.0, 0.0), dt_s=0.5) == WaypointStatus.OVERSHOT
