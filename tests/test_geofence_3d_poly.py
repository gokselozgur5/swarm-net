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


def test_3d_containment_altitude_bounds_and_concave_notch() -> None:
    fence = Geofence3DPoly(L_SHAPE, min_alt=10.0, max_alt=50.0)
    assert fence.contains(Vec3(2.0, 2.0, 30.0)) is True
    assert fence.contains(Vec3(2.0, 2.0, 10.0)) is True
    assert fence.contains(Vec3(2.0, 2.0, 50.0)) is True
    assert fence.contains(Vec3(2.0, 2.0, 9.99)) is False
    assert fence.contains(Vec3(2.0, 2.0, 50.01)) is False
    assert fence.contains(Vec3(6.0, 6.0, 30.0)) is False


def test_signed_distance_inside_boundary_outside_and_corner() -> None:
    fence = Geofence3DPoly(L_SHAPE, min_alt=10.0, max_alt=50.0)
    assert fence.signed_distance(Vec3(2.0, 2.0, 30.0)) == pytest.approx(-2.0)
    assert fence.signed_distance(Vec3(2.0, 2.0, 11.0)) == pytest.approx(-1.0)
    assert fence.signed_distance(Vec3(0.0, 5.0, 30.0)) == pytest.approx(0.0)
    assert fence.signed_distance(Vec3(6.0, 6.0, 30.0)) == pytest.approx(2.0)
    assert fence.signed_distance(Vec3(2.0, 2.0, 54.0)) == pytest.approx(4.0)
    assert fence.signed_distance(Vec3(13.0, 2.0, 54.0)) == pytest.approx(5.0)


def test_keep_out_containment_and_signed_distance_polarity() -> None:
    nfz = Geofence3DPoly(U_SHAPE, min_alt=5.0, max_alt=25.0, mode=FenceMode.KEEP_OUT)
    assert nfz.contains(Vec3(6.0, 6.0, 15.0)) is True
    assert nfz.contains(Vec3(2.0, 2.0, 15.0)) is False
    assert nfz.contains(Vec3(2.0, 2.0, 30.0)) is True
    assert nfz.signed_distance(Vec3(2.0, 2.0, 15.0)) == pytest.approx(2.0)
    assert nfz.signed_distance(Vec3(6.0, 6.0, 15.0)) == pytest.approx(-2.0)


def test_push_out_vector_and_clamp_keep_in() -> None:
    fence = Geofence3DPoly(L_SHAPE, min_alt=10.0, max_alt=50.0)
    assert fence.push_out_vector(Vec3(2.0, 2.0, 20.0)) == Vec3(0.0, 0.0, 0.0)
    v_side = fence.push_out_vector(Vec3(12.0, 2.0, 25.0))
    assert (v_side.x, v_side.y, v_side.z) == pytest.approx((-2.0, 0.0, 0.0))
    v_corner = fence.push_out_vector(Vec3(13.0, 2.0, 54.0))
    assert (v_corner.x, v_corner.y, v_corner.z) == pytest.approx((-3.0, 0.0, -4.0))
    assert math.hypot(v_corner.x, v_corner.y, v_corner.z) == pytest.approx(5.0)
    clamped = fence.clamp(Vec3(13.0, 2.0, 54.0))
    assert fence.contains(clamped) is True
    assert clamped == Vec3(10.0, 2.0, 50.0)


def test_push_out_vector_keep_out_shortest_exit_and_swarm_eval() -> None:
    nfz = Geofence3DPoly(U_SHAPE, min_alt=10.0, max_alt=30.0, mode=FenceMode.KEEP_OUT)
    v_wall = nfz.push_out_vector(Vec3(1.0, 5.0, 20.0))
    assert (v_wall.x, v_wall.y, v_wall.z) == pytest.approx((-1.0, 0.0, 0.0))
    v_roof = nfz.push_out_vector(Vec3(2.0, 2.0, 29.0))
    assert (v_roof.x, v_roof.y, v_roof.z) == pytest.approx((0.0, 0.0, 1.0))
    results = nfz.evaluate_swarm({"d1": Vec3(6.0, 6.0, 20.0), "d2": Vec3(2.0, 2.0, 29.0)})
    assert results["d1"].inside is True
    assert results["d1"].push_out == Vec3(0.0, 0.0, 0.0)
    assert results["d2"].inside is False
    assert results["d2"].clamped_point == Vec3(2.0, 2.0, 30.0)


@pytest.mark.parametrize("mode", list(FenceMode))
@pytest.mark.parametrize("method", ["contains", "signed_distance", "push_out_vector", "clamp", "evaluate"])
@pytest.mark.parametrize("point", [
    Vec3(math.nan, 1.0, 1.0), Vec3(1.0, math.inf, 1.0), Vec3(1.0, 1.0, -math.inf),
])
def test_queries_reject_non_finite_position(mode, method, point):
    fence = Geofence3DPoly(L_SHAPE, 0.0, 10.0, mode)
    with pytest.raises(ValueError, match="finite"):
        getattr(fence, method)(point)


@pytest.mark.parametrize("vertices", [
    ((0., 0.), (8., 0.), (4., 4.)),
    ((0., 0.), (4., -4.), (8., 0.), (4., 4.)),
], ids=["triangle", "diamond"])
@pytest.mark.parametrize("point,inside", [
    ((5., 2.), True), ((6., 2.), True), ((7., 2.), False),
], ids=["inside", "on_edge", "outside_within_edge_bounds"])
def test_slanted_boundary(vertices, point, inside):
    fence = Geofence3DPoly(vertices, 0.0, 2.0)
    assert fence.contains(Vec3(*point, 1.0)) is inside
