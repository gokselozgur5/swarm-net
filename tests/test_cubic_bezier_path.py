"""Unit tests for swarm_net.cubic_bezier_path."""

import math
import pytest

from swarm_net.cubic_bezier_path import CubicBezier3D


def test_rejects_non_finite_and_invalid_params() -> None:
    with pytest.raises(ValueError):
        CubicBezier3D((math.nan, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 1.0, 1.0))

    curve = CubicBezier3D((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, 0.0), (3.0, 0.0, 0.0))
    for bad_t in (-0.1, 1.1, math.inf, math.nan):
        with pytest.raises(ValueError):
            curve.position(bad_t)

    for bad_steps in (0, 1, 3):
        with pytest.raises(ValueError):
            curve.arc_length(bad_steps)


def test_straight_line_endpoints_zero_curvature_and_exact_length() -> None:
    curve = CubicBezier3D(
        (0.0, 0.0, 0.0),
        (1.0, 2.0, 2.0),
        (2.0, 4.0, 4.0),
        (3.0, 6.0, 6.0),
    )
    assert curve.position(0.0) == (0.0, 0.0, 0.0)
    assert curve.position(1.0) == (3.0, 6.0, 6.0)
    sample = curve.sample(0.5)
    assert abs(sample.curvature) < 1e-12
    assert math.isclose(curve.arc_length(10), 9.0, rel_tol=1e-9)


def test_curved_3d_path_has_positive_curvature() -> None:
    curve = CubicBezier3D(
        (0.0, 0.0, 0.0),
        (0.0, 2.0, 0.0),
        (2.0, 2.0, 1.0),
        (2.0, 0.0, 2.0),
    )
    sample = curve.sample(0.5)
    assert sample.curvature > 0.0
    assert curve.arc_length(20) > math.hypot(2.0, 2.0)
