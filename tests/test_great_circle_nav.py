"""Unit tests for swarm_net.great_circle_nav."""

import math
import pytest

from swarm_net.great_circle_nav import (
    EARTH_RADIUS_M,
    GeoPoint,
    cross_track_distance_m,
    destination_point,
    final_bearing_deg,
    haversine_distance_m,
    initial_bearing_deg,
)


def test_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        GeoPoint(math.nan, 0.0)
    with pytest.raises(ValueError):
        GeoPoint(91.0, 0.0)
    with pytest.raises(ValueError):
        GeoPoint(0.0, -181.0)
    p = GeoPoint(0.0, 0.0)
    with pytest.raises(ValueError):
        haversine_distance_m(p, p, 0.0)


def test_haversine_and_bearings_known_points() -> None:
    a, b = GeoPoint(0.0, 0.0), GeoPoint(0.0, 1.0)
    d = haversine_distance_m(a, b, EARTH_RADIUS_M)
    assert abs(d - 111_195.0) < 100.0
    assert abs(initial_bearing_deg(a, b) - 90.0) < 1e-6
    assert abs(final_bearing_deg(a, b) - 90.0) < 1e-6


def test_destination_and_cross_track_roundtrip() -> None:
    start = GeoPoint(37.7749, -122.4194)
    dest = destination_point(start, 45.0, 10_000.0, EARTH_RADIUS_M)
    dist = haversine_distance_m(start, dest, EARTH_RADIUS_M)
    assert abs(dist - 10_000.0) < 1e-3
    xtd = cross_track_distance_m(start, dest, dest, EARTH_RADIUS_M)
    assert abs(xtd) < 1e-3
