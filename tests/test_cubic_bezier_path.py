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


def test_rejects_bezier_speed_at_or_below_velocity_floor() -> None:
    vee = 1e-12
    floor_s = vee / 3.0

    curve_zero = CubicBezier3D((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    sample_zero = curve_zero.sample(0.0)
    assert sample_zero.velocity == (0.0, 0.0, 0.0)
    assert sample_zero.curvature == 0.0

    curve_at_floor = CubicBezier3D(
        (0.0, 0.0, 0.0),
        (floor_s, 0.0, 0.0),
        (0.0, floor_s, 0.0),
        (floor_s, floor_s, 0.0),
    )
    with pytest.raises(ValueError, match="velocity norm must exceed 1e-12"):
        curve_at_floor.sample(0.0)

    just_above_s = 1.000001e-12 / 3.0
    curve_just_above = CubicBezier3D(
        (0.0, 0.0, 0.0),
        (just_above_s, 0.0, 0.0),
        (0.0, just_above_s, 0.0),
        (just_above_s, just_above_s, 0.0),
    )
    sample_just_above = curve_just_above.sample(0.0)
    assert sample_just_above.velocity == (1.000001e-12, 0.0, 0.0)
    assert sample_just_above.curvature == 1999998000002.0

    above_s = 1e-11 / 3.0
    curve_above = CubicBezier3D(
        (0.0, 0.0, 0.0),
        (above_s, 0.0, 0.0),
        (0.0, above_s, 0.0),
        (above_s, above_s, 0.0),
    )
    sample_above = curve_above.sample(0.0)
    assert sample_above.velocity == (1e-11, 0.0, 0.0)
    assert sample_above.curvature == 200000000000.0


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


def test_constant_bezier_stays_exact() -> None:
    curve_01 = CubicBezier3D(
        (0.1, 0.1, 0.1),
        (0.1, 0.1, 0.1),
        (0.1, 0.1, 0.1),
        (0.1, 0.1, 0.1),
    )
    assert curve_01.position(0.3) == (0.1, 0.1, 0.1)

    curve_02 = CubicBezier3D(
        (0.2, 0.2, 0.2),
        (0.2, 0.2, 0.2),
        (0.2, 0.2, 0.2),
        (0.2, 0.2, 0.2),
    )
    assert curve_02.position(0.3) == (0.2, 0.2, 0.2)

    mixed = CubicBezier3D((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (1.0, 1.0, 0.0))
    assert mixed.position(0.5) == (0.5, 0.5, 0.0)
