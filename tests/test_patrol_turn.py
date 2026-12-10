"""Parity tests for a rate-limited turn from the current pose."""

import math

import pytest

from swarm_net.patrol_turn import TurnInput, patrol_turn


def _sample(rate, heading, target_x, target_y, dt=1.0):
    return TurnInput(0.0, 0.0, target_x, target_y, 0.0, heading, rate, dt)


def test_small_error_is_applied_in_full():
    out = patrol_turn(_sample(1.0, 0.2, 10.0, 0.0))
    assert out.aim_rad == pytest.approx(0.0, abs=1e-12)
    assert out.error_rad == pytest.approx(-0.2, abs=1e-12)
    assert out.applied_rad == pytest.approx(-0.2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_large_error_is_clamped_to_the_rate():
    out = patrol_turn(_sample(0.4, 0.0, 0.0, 10.0, dt=0.5))
    assert out.aim_rad == pytest.approx(math.pi / 2, abs=1e-12)
    assert out.error_rad == pytest.approx(math.pi / 2, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.2, abs=1e-12)


def test_a_zero_rate_is_rejected():
    with pytest.raises(ValueError, match="max_rate_rad_s must be finite and > 0"):
        patrol_turn(_sample(0.0, 0.0, 10.0, 0.0))
