"""Tests for polygon geofence containment and boundary projection."""

import pytest

from swarm_net.poly_fence import PolyFence, point_in_polygon, project_to_boundary

SQUARE = ((0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0))
L_SHAPE = ((0.0, 0.0), (6.0, 0.0), (6.0, 3.0), (3.0, 3.0), (3.0, 6.0), (0.0, 6.0))


def test_point_in_polygon_square_and_concave() -> None:
    assert point_in_polygon((5.0, 5.0), SQUARE) is True
    assert point_in_polygon((12.0, 5.0), SQUARE) is False
    assert point_in_polygon((0.0, 5.0), SQUARE) is True
    assert point_in_polygon((1.5, 4.5), L_SHAPE) is True
    assert point_in_polygon((4.5, 4.5), L_SHAPE) is False


def test_project_to_boundary_edges_and_corners() -> None:
    assert project_to_boundary((12.0, 5.0), SQUARE) == pytest.approx((10.0, 5.0))
    assert project_to_boundary((12.0, 14.0), SQUARE) == pytest.approx((10.0, 10.0))
    assert project_to_boundary((5.0, -2.0), SQUARE) == pytest.approx((5.0, 0.0))


def test_poly_fence_contains_and_clamp() -> None:
    fence = PolyFence(SQUARE)
    assert fence.contains((3.0, 4.0)) is True
    assert fence.clamp((3.0, 4.0)) == (3.0, 4.0)
    assert fence.clamp((15.0, 4.0)) == pytest.approx((10.0, 4.0))


def test_invalid_polygon_raises() -> None:
    with pytest.raises(ValueError):
        point_in_polygon((0.0, 0.0), ((0.0, 0.0), (1.0, 1.0)))
    with pytest.raises(ValueError):
        project_to_boundary((0.0, 0.0), ((0.0, 0.0),))


@pytest.mark.parametrize("vertices", [
    ((0., 0.), (8., 0.), (4., 4.)),
    ((0., 0.), (4., -4.), (8., 0.), (4., 4.)),
], ids=["triangle", "diamond"])
@pytest.mark.parametrize("point,inside", [
    ((5., 2.), True), ((6., 2.), True), ((7., 2.), False),
], ids=["inside", "on_edge", "outside_within_edge_bounds"])
def test_slanted_boundary(vertices, point, inside):
    fence = PolyFence(vertices)
    assert fence.contains(point) is inside


@pytest.mark.parametrize("bad_point", [
    (float("nan"), 0.0),
    (0.0, float("inf")),
    (float("-inf"), 5.0),
])
def test_non_finite_point_raises(bad_point: tuple[float, float]) -> None:
    with pytest.raises(ValueError):
        point_in_polygon(bad_point, SQUARE)
    with pytest.raises(ValueError):
        project_to_boundary(bad_point, SQUARE)


def test_non_finite_polygon_vertex_raises() -> None:
    bad_poly = ((0.0, 0.0), (float("nan"), 0.0), (10.0, 10.0))
    with pytest.raises(ValueError):
        point_in_polygon((1.0, 1.0), bad_poly)
    with pytest.raises(ValueError):
        project_to_boundary((1.0, 1.0), bad_poly)


def test_on_segment_scale_invariant() -> None:
    large_tri = ((0.0, 0.0), (1e6, 1e6), (0.0, 1e6))
    assert point_in_polygon((500000.0 + 1e-10, 500000.0), large_tri) is True
    tiny_tri = ((0.0, 0.0), (1e-6, 0.0), (0.0, 1e-6))
    assert point_in_polygon((8e-7, 8e-7), tiny_tri) is False
