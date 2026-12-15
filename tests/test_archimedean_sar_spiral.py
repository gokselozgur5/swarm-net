"""Unit tests for archimedean_sar_spiral."""

import math
import pytest

from swarm_net.archimedean_sar_spiral import (
    SpiralConfig,
    SpiralWaypoint,
    generate_spiral_waypoints,
    total_path_length,
)


def _sample_config() -> SpiralConfig:
    return SpiralConfig(
        center_x=10.0,
        center_y=-5.0,
        lane_spacing_m=12.0,
        max_radius_m=30.0,
        arc_step_m=2.0,
        initial_angle_rad=0.0,
    )


def test_validation_errors() -> None:
    """Reject non-finite or non-positive parameters."""
    with pytest.raises(ValueError):
        SpiralConfig(math.nan, 0.0, 10.0, 20.0, 1.0).validate()
    with pytest.raises(ValueError):
        SpiralConfig(0.0, 0.0, 0.0, 20.0, 1.0).validate()
    with pytest.raises(ValueError):
        SpiralConfig(0.0, 0.0, 10.0, -5.0, 1.0).validate()
    with pytest.raises(ValueError):
        SpiralConfig(0.0, 0.0, 10.0, 20.0, 0.0).validate()


def test_spiral_generation_and_length() -> None:
    """Verify monotonic radius growth, bounds, and path length."""
    cfg = _sample_config()
    wps = generate_spiral_waypoints(cfg)
    assert len(wps) > 10
    assert math.isclose(wps[0].x, 10.0, abs_tol=1e-9)
    assert math.isclose(wps[0].y, -5.0, abs_tol=1e-9)
    assert wps[-1].radius_m <= cfg.max_radius_m + 1e-9
    for a, b in zip(wps, wps[1:]):
        assert b.radius_m >= a.radius_m
    assert total_path_length(wps) > cfg.max_radius_m


def test_total_path_length_reports_equal_segments() -> None:
    """Equal axis hops must total segment length times count."""
    hop01 = [
        SpiralWaypoint(x, 0.0, radius_m=0.0, angle_rad=0.0)
        for x in (0.0, 0.1) * 5 + (0.0,)
    ]
    assert total_path_length(hop01) == 1.0

    hop37 = [
        SpiralWaypoint(x, 0.0, radius_m=0.0, angle_rad=0.0)
        for x in (0.0, 3.7) * 5 + (0.0,)
    ]
    assert total_path_length(hop37) == 37.0

    wp = lambda x, y: SpiralWaypoint(x, y, radius_m=0.0, angle_rad=0.0)
    assert total_path_length([wp(0.0, 0.0), wp(0.1, 0.0)]) == 0.1

    unequal = [wp(0.0, 0.0), wp(0.1, 0.0), wp(0.1 + 0.2, 0.0)]
    assert total_path_length(unequal) == 0.30000000000000004

    assert total_path_length([wp(0.0, 0.0)]) == 0.0
    assert total_path_length([]) == 0.0
