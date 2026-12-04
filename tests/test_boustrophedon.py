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
