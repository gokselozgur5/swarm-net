"""Unit tests for 2D polygon geofence checker."""

import math
import pytest

from swarm_net.polygon_geofence_check import GeofenceMode, polygon_geofence_check

SQUARE = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]


def test_inside_keep_in_and_keep_out() -> None:
    res_in = polygon_geofence_check(SQUARE, (5.0, 5.0), GeofenceMode.KEEP_IN)
    assert res_in.inside is True
    assert res_in.violation is False
    assert math.isclose(res_in.signed_distance_m, 5.0, abs_tol=1e-9)

    res_out = polygon_geofence_check(SQUARE, (5.0, 5.0), GeofenceMode.KEEP_OUT)
    assert res_out.inside is True
    assert res_out.violation is True


def test_outside_keep_in_and_keep_out() -> None:
    res_in = polygon_geofence_check(SQUARE, (12.0, 5.0), GeofenceMode.KEEP_IN)
    assert res_in.inside is False
    assert res_in.violation is True
    assert math.isclose(res_in.signed_distance_m, -2.0, abs_tol=1e-9)

    res_out = polygon_geofence_check(SQUARE, (12.0, 5.0), GeofenceMode.KEEP_OUT)
    assert res_out.inside is False
    assert res_out.violation is False


@pytest.mark.parametrize(
    "polygon,point",
    [
        ([(0.0, 0.0), (1.0, 1.0)], (0.5, 0.5)),
        (SQUARE, (math.nan, 5.0)),
        ([(0.0, 0.0), (math.inf, 0.0), (0.0, 1.0)], (0.5, 0.5)),
    ],
)
def test_invalid_inputs_raise(polygon, point) -> None:
    with pytest.raises(ValueError):
        polygon_geofence_check(polygon, point, GeofenceMode.KEEP_IN)
