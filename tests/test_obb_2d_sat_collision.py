"""Unit tests for 2D OBB SAT collision and MTV solver."""

import math
import pytest

from swarm_net.obb_2d_sat_collision import Obb2D, check_obb_2d_sat


def test_separated_obbs() -> None:
    a = Obb2D(0.0, 0.0, 1.0, 1.0, 0.0)
    b = Obb2D(3.0, 0.0, 1.0, 1.0, 0.0)
    res = check_obb_2d_sat(a, b)
    assert not res.colliding
    assert res.penetration_depth == 0.0


def test_axis_aligned_overlap_mtv() -> None:
    a = Obb2D(0.0, 0.0, 2.0, 2.0, 0.0)
    b = Obb2D(3.0, 0.0, 2.0, 2.0, 0.0)
    res = check_obb_2d_sat(a, b)
    assert res.colliding
    assert math.isclose(res.penetration_depth, 1.0, abs_tol=1e-9)
    assert math.isclose(res.mtv_x, 1.0, abs_tol=1e-9)
    assert math.isclose(res.mtv_y, 0.0, abs_tol=1e-9)


def test_rotated_overlap() -> None:
    a = Obb2D(0.0, 0.0, 1.0, 1.0, math.pi / 4.0)
    b = Obb2D(1.5, 0.0, 1.0, 1.0, 0.0)
    res = check_obb_2d_sat(a, b)
    assert res.colliding
    assert res.penetration_depth > 0.0


def test_invalid_inputs() -> None:
    valid = Obb2D(0.0, 0.0, 1.0, 1.0, 0.0)
    with pytest.raises(ValueError):
        check_obb_2d_sat(Obb2D(math.nan, 0.0, 1.0, 1.0, 0.0), valid)
    with pytest.raises(ValueError):
        check_obb_2d_sat(valid, Obb2D(0.0, 0.0, 0.0, 1.0, 0.0))
