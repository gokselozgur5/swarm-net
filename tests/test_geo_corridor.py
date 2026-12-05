"""Unit tests for 3D airspace corridor reservation and deconfliction."""

import pytest

from swarm_net.geo_corridor import (
    CorridorSpec,
    GeoCorridorManager,
    corridor_contains_point,
    corridors_conflict,
    point_to_segment_distance,
    segment_to_segment_distance,
    suggest_altitude_shift,
    suggest_deconfliction,
    suggest_time_shift,
)
from swarm_net.models import Vec3


def test_corridor_spec_validation() -> None:
    with pytest.raises(ValueError):
        CorridorSpec(Vec3(0, 0, 10), Vec3(10, 0, 10), radius_m=0.0, t_start=0.0, t_end=10.0)
    with pytest.raises(ValueError):
        CorridorSpec(Vec3(0, 0, 10), Vec3(10, 0, 10), radius_m=5.0, t_start=10.0, t_end=10.0)
    with pytest.raises(ValueError):
        CorridorSpec(
            Vec3(0, 0, 50), Vec3(10, 0, 50), 5.0, 0.0, 10.0, min_alt_m=80.0, max_alt_m=40.0
        )


def test_segment_distance_and_containment() -> None:
    assert point_to_segment_distance(Vec3(5, 3, 4), Vec3(0, 0, 0), Vec3(10, 0, 0)) == pytest.approx(5.0)
    assert point_to_segment_distance(Vec3(3, 4, 0), Vec3(0, 0, 0), Vec3(0, 0, 0)) == pytest.approx(5.0)
    assert segment_to_segment_distance(
        Vec3(0, 0, 10), Vec3(20, 0, 10), Vec3(10, -5, 16), Vec3(10, 5, 16)
    ) == pytest.approx(6.0)

    c = CorridorSpec(Vec3(0, 0, 20), Vec3(100, 0, 20), 5.0, 10.0, 30.0, min_alt_m=17.0, max_alt_m=23.0)
    assert corridor_contains_point(c, Vec3(50, 2, 22), t=15.0) is True
    assert corridor_contains_point(c, Vec3(50, 2, 24), t=15.0) is False
    assert corridor_contains_point(c, Vec3(50, 2, 22), t=30.0) is False
