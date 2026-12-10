"""Parity tests for a new order that starts from the pose just reached."""

import pytest

from swarm_net.patrol_order import OrderInput, patrol_order


def _sample(next_x, next_y, next_dt):
    return OrderInput(
        0.0, 0.0, 10.0, 0.0, next_x, next_y, 0.0, 0.2, 4.0, 1.0, 2.0, next_dt, 1.0
    )


def test_the_new_order_starts_where_the_first_tick_landed():
    out = patrol_order(_sample(8.0, 10.0, 1.0))
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(4.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(6.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(1.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(1.0, abs=1e-12)
    assert out.captured is False


def test_a_new_order_on_the_landing_does_not_return_to_the_origin():
    out = patrol_order(_sample(8.0, 0.0, 1.0))
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.captured is True


def test_a_zero_rate_is_rejected():
    inp = OrderInput(0.0, 0.0, 10.0, 0.0, 8.0, 10.0, 0.0, 0.2, 4.0, 0.0, 2.0, 1.0, 1.0)
    with pytest.raises(ValueError):
        patrol_order(inp)
