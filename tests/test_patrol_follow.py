"""Parity tests for the closing speed toward a new order."""

import pytest

from swarm_net.patrol_follow import FollowInput, patrol_follow


def _sample(next_x, next_y):
    return FollowInput(
        0.0, 0.0, 10.0, 0.0, next_x, next_y, 0.0, 0.2, 4.0, 1.0, 2.0, 1.0, 1.0
    )


def test_closure_matches_the_speed_toward_the_new_order():
    out = patrol_follow(_sample(8.0, 10.0))
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(4.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(6.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.captured is False


def test_a_hold_on_the_landing_closes_at_zero():
    out = patrol_follow(_sample(8.0, 0.0))
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.captured is True
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)


def test_arrival_on_the_new_order_closes_at_zero():
    out = patrol_follow(_sample(8.0, 3.0))
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(3.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.captured is True
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)
