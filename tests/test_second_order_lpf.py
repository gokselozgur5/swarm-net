"""Unit tests for SecondOrderLpf."""

import math
import pytest

from swarm_net.second_order_lpf import SecondOrderLpf


@pytest.mark.parametrize("bad", [0.0, -10.0, math.nan, math.inf, -math.inf])
def test_rejects_invalid_params(bad: float) -> None:
    with pytest.raises(ValueError):
        SecondOrderLpf(bad, 0.001)
    with pytest.raises(ValueError):
        SecondOrderLpf(100.0, bad)


def test_step_response_converges_without_overshoot() -> None:
    lpf = SecondOrderLpf(100.0, 0.0005)
    prev = 0.0
    for _ in range(200):
        out = lpf.step(100.0)
        assert prev <= out <= 100.0
        prev = out
    assert abs(lpf.output - 100.0) < 1e-3


def test_dynamic_retune_preserves_state_and_updates_gain() -> None:
    lpf = SecondOrderLpf(80.0, 0.0005)
    k_low = lpf.k
    mid = lpf.step(50.0)
    lpf.set_cutoff_hz(200.0)
    assert lpf.k > k_low
    assert lpf.output == mid
    with pytest.raises(ValueError):
        lpf.set_cutoff_hz(-5.0)


def test_ignores_non_finite_input_and_resets() -> None:
    lpf = SecondOrderLpf(100.0, 0.001)
    v = lpf.step(25.0)
    assert lpf.step(math.nan) == v
    assert lpf.step(math.inf) == v
    lpf.reset(42.0)
    assert lpf.output == 42.0
