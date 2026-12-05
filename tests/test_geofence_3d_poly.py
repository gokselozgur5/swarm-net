"""Unit tests for concave 3D prism geofence geometry and recovery vectors."""

import math
import pytest

from swarm_net.geofence_3d_poly import (
    FenceMode,
    Geofence3DPoly,
    closest_point_on_polygon_2d,
    point_in_polygon_2d,
)
from swarm_net.models import Vec3

L_SHAPE = ((0.0, 0.0), (10.0, 0.0), (10.0, 4.0), (4.0, 4.0), (4.0, 10.0), (0.0, 10.0))
U_SHAPE = (
    (0.0, 0.0), (12.0, 0.0), (12.0, 10.0), (8.0, 10.0),
    (8.0, 4.0), (4.0, 4.0), (4.0, 10.0), (0.0, 10.0),
)


def test_validation_rejects_invalid_polygon_and_altitudes() -> None:
    with pytest.raises(ValueError, match="3 finite vertices"):
        Geofence3DPoly(((0.0, 0.0), (1.0, 1.0)), min_alt=0.0, max_alt=10.0)
    with pytest.raises(ValueError, match="non-zero"):
        Geofence3DPoly(((0.0, 0.0), (5.0, 0.0), (10.0, 0.0)), min_alt=0.0, max_alt=10.0)
    with pytest.raises(ValueError, match="finite"):
        Geofence3DPoly(L_SHAPE, min_alt=0.0, max_alt=float("inf"))
    with pytest.raises(ValueError, match="max_alt"):
        Geofence3DPoly(L_SHAPE, min_alt=20.0, max_alt=10.0)


def test_2d_ray_casting_concave_and_boundary() -> None:
    assert point_in_polygon_2d(2.0, 2.0, L_SHAPE) is True
    assert point_in_polygon_2d(2.0, 8.0, L_SHAPE) is True
    assert point_in_polygon_2d(6.0, 6.0, L_SHAPE) is False
    assert point_in_polygon_2d(4.0, 4.0, L_SHAPE) is True
    assert point_in_polygon_2d(6.0, 6.0, U_SHAPE) is False
    assert point_in_polygon_2d(10.0, 8.0, U_SHAPE) is True


def test_closest_point_on_concave_boundary() -> None:
    cx, cy, dist = closest_point_on_polygon_2d(6.0, 6.0, L_SHAPE)
    assert math.isclose(dist, 2.0, abs_tol=1e-9)
    assert (cx, cy) in {(6.0, 4.0), (4.0, 6.0)}
    cx2, cy2, dist2 = closest_point_on_polygon_2d(6.0, 8.0, U_SHAPE)
    assert (cx2, cy2) == pytest.approx((4.0, 8.0)) or (cx2, cy2) == pytest.approx((8.0, 8.0))
    assert dist2 == pytest.approx(2.0)
