"""Unit tests for Q1.15 saturating fixed-point arithmetic."""

import math
import pytest

from swarm_net.fixed_point_q15 import (
    Q15_MAX,
    Q15_MIN,
    float_to_q15,
    q15_add,
    q15_mac,
    q15_mul,
    q15_sub,
    q15_to_float,
)


def test_float_conversion_and_guards() -> None:
    with pytest.raises(ValueError):
        float_to_q15(math.nan)
    with pytest.raises(ValueError):
        float_to_q15(math.inf)
    with pytest.raises(ValueError):
        float_to_q15(-math.inf)
    assert float_to_q15(1.5) == Q15_MAX
    assert float_to_q15(-1.5) == Q15_MIN
    assert float_to_q15(2.5 / 32768.0) == 3
    assert float_to_q15(-2.5 / 32768.0) == -3
    half = float_to_q15(0.5)
    assert abs(q15_to_float(half) - 0.5) < 1e-4


def test_saturating_operations() -> None:
    assert q15_add(Q15_MAX, 1) == Q15_MAX
    assert q15_sub(Q15_MIN, 1) == Q15_MIN
    assert q15_mul(Q15_MIN, Q15_MIN) == Q15_MAX
    half = float_to_q15(0.5)
    assert abs(q15_to_float(q15_mul(half, half)) - 0.25) < 1e-4
    assert abs(q15_to_float(q15_mac(half, half, half)) - 0.75) < 1e-4
