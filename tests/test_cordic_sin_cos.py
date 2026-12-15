"""Unit tests for the iterative CORDIC sin/cos and atan2/hypot module."""

import math
import pytest
from swarm_net.cordic_sin_cos import CordicConfig, cordic_atan2_hypot, cordic_sin_cos


def test_sin_cos_all_quadrants() -> None:
    for deg in range(-360, 361, 15):
        rad = math.radians(deg)
        s, c = cordic_sin_cos(rad)
        assert abs(s - math.sin(rad)) < 1e-6
        assert abs(c - math.cos(rad)) < 1e-6


def test_atan2_hypot_quadrants_and_origin() -> None:
    assert cordic_atan2_hypot(0.0, 0.0) == (0.0, 0.0)
    for y, x in [(3.0, 4.0), (4.0, -3.0), (-3.0, -4.0), (-4.0, 3.0)]:
        ang, hyp = cordic_atan2_hypot(y, x)
        assert abs(ang - math.atan2(y, x)) < 1e-6
        assert abs(hyp - math.hypot(x, y)) < 1e-5


def test_in_range_angle_is_not_wrapped() -> None:
    assert cordic_sin_cos(0.1) != cordic_sin_cos(0.10000000000000009)
    assert cordic_sin_cos(-0.1) != cordic_sin_cos(-0.10000000000000009)
    assert cordic_sin_cos(0.1 + 2 * math.pi) != cordic_sin_cos(0.1)
    assert cordic_sin_cos(math.pi) == cordic_sin_cos(-math.pi)


def test_guards() -> None:
    with pytest.raises(ValueError):
        cordic_sin_cos(math.nan)
    with pytest.raises(ValueError):
        cordic_atan2_hypot(1.0, math.inf)
    with pytest.raises(ValueError):
        cordic_sin_cos(0.5, CordicConfig(iterations=0))
    with pytest.raises(ValueError):
        cordic_sin_cos(0.5, CordicConfig(iterations=53))
