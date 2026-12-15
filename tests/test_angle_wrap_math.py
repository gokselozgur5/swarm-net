"""Unit tests for swarm_net.angle_wrap_math."""

import math
import pytest

from swarm_net.angle_wrap_math import (
    circular_mean,
    lerp_angle,
    shortest_diff,
    wrap_2pi,
    wrap_pi,
)


def test_wrap_bounds_and_non_finite() -> None:
    assert abs(wrap_pi(math.pi) + math.pi) < 1e-12
    assert abs(wrap_pi(-math.pi) + math.pi) < 1e-12
    assert abs(wrap_pi(3.0 * math.pi) + math.pi) < 1e-12
    assert abs(wrap_2pi(-0.5) - (math.tau - 0.5)) < 1e-12
    assert wrap_2pi(math.tau) == 0.0
    with pytest.raises(ValueError):
        wrap_pi(math.nan)
    with pytest.raises(ValueError):
        wrap_2pi(math.inf)


def test_diff_and_lerp_shortest_arc() -> None:
    d = shortest_diff(math.pi - 0.1, -math.pi + 0.1)
    assert abs(d - 0.2) < 1e-12
    mid = lerp_angle(math.pi - 0.2, -math.pi + 0.2, 0.5)
    assert abs(abs(mid) - math.pi) < 1e-12
    assert abs(lerp_angle(0.0, 1.0, 2.0) - 1.0) < 1e-12
    with pytest.raises(ValueError):
        lerp_angle(0.0, 1.0, math.nan)


def test_circular_mean_valid_and_degenerate() -> None:
    m = circular_mean([math.pi - 0.1, -math.pi + 0.1])
    assert abs(abs(m) - math.pi) < 1e-12
    with pytest.raises(ValueError):
        circular_mean([])
    with pytest.raises(ValueError):
        circular_mean([0.0, math.pi])
    with pytest.raises(ValueError):
        circular_mean([0.0, -math.inf])


def test_equal_angles_stay_exact() -> None:
    assert circular_mean([0.1, 0.1]) == 0.1
    assert circular_mean([1.0, 1.0, 1.0]) == 1.0
    assert circular_mean([0.1, 0.2]) == 0.15


def test_equal_angle_lerp_stays_exact() -> None:
    assert lerp_angle(0.1, 0.1, 0.3) == 0.1
    assert lerp_angle(-0.1, -0.1, 0.3) == -0.1
    assert lerp_angle(0.1, 0.2, 0.5) == 0.1499999999999999
    assert lerp_angle(math.pi, math.pi, 0.3) == -math.pi
