"""Unit tests for polygon boustrophedon sweep path generator."""

import math
import pytest

from swarm_net.boustrophedon import generate_boustrophedon_path


def test_rectangle_horizontal_sweep():
    rect = [(0.0, 0.0), (10.0, 0.0), (10.0, 4.0), (0.0, 4.0)]
    path = generate_boustrophedon_path(rect, spacing=2.0, angle_deg=0.0)
    assert len(path) == 4
    assert math.isclose(path[0][0], 0.0) and math.isclose(path[1][0], 10.0)
    assert math.isclose(path[2][0], 10.0) and math.isclose(path[3][0], 0.0)
    assert math.isclose(path[0][1], 1.0) and math.isclose(path[2][1], 3.0)


def test_rectangle_vertical_sweep():
    rect = [(0.0, 0.0), (4.0, 0.0), (4.0, 10.0), (0.0, 10.0)]
    path = generate_boustrophedon_path(rect, spacing=2.0, angle_deg=90.0)
    assert len(path) == 4
    assert math.isclose(path[0][0], 3.0, abs_tol=1e-9)
    assert math.isclose(path[2][0], 1.0, abs_tol=1e-9)


def test_triangle_sweep_non_empty():
    tri = [(0.0, 0.0), (6.0, 0.0), (3.0, 6.0)]
    path = generate_boustrophedon_path(tri, spacing=1.5)
    assert len(path) >= 4
    for x, y in path:
        assert 0.0 <= x <= 6.0 and 0.0 <= y <= 6.0


def test_invalid_inputs_raise():
    with pytest.raises(ValueError):
        generate_boustrophedon_path([(0.0, 0.0), (1.0, 1.0)], spacing=1.0)
    with pytest.raises(ValueError):
        generate_boustrophedon_path([(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)], spacing=0.0)


def test_non_multiple_height_covers_far_edge():
    rect = [(0.0, 0.0), (10.0, 0.0), (10.0, 4.9), (0.0, 4.9)]
    path = generate_boustrophedon_path(rect, spacing=2.0, angle_deg=0.0)
    assert len(path) == 6
    lane_ys = sorted({round(y, 6) for _, y in path})
    assert len(lane_ys) == 3
    assert lane_ys[-1] >= 4.9 - 1.0 - 1e-9


def test_thin_polygon_produces_single_lane():
    rect = [(0.0, 0.0), (10.0, 0.0), (10.0, 0.9), (0.0, 0.9)]
    path = generate_boustrophedon_path(rect, spacing=2.0, angle_deg=0.0)
    assert len(path) == 2
    assert all(0.0 < y < 0.9 for _, y in path)


def test_rotated_non_multiple_width_covers_far_edge():
    rect = [(0.0, 0.0), (4.9, 0.0), (4.9, 10.0), (0.0, 10.0)]
    path = generate_boustrophedon_path(rect, spacing=2.0, angle_deg=90.0)
    assert len(path) == 6
    assert min(x for x, _ in path) <= 1.0 + 1e-9


def test_non_finite_inputs_raise():
    rect = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    for bad_spacing in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError, match="finite"):
            generate_boustrophedon_path(rect, spacing=bad_spacing)
    for bad_angle in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError, match="finite"):
            generate_boustrophedon_path(rect, spacing=2.0, angle_deg=bad_angle)


def test_non_finite_polygon_vertices_raise():
    for bad in (float("nan"), float("inf"), float("-inf")):
        poly = [(0.0, 0.0), (10.0, bad), (10.0, 10.0)]
        with pytest.raises(ValueError, match="finite"):
            generate_boustrophedon_path(poly, spacing=2.0)
