"""Parity tests for the closing speed after a paced dash."""

import pytest

from swarm_net.patrol_after import AfterInput, patrol_after


def _sample(tx, heading, max_speed, dt, radius):
    return AfterInput(0.0, 0.0, tx, 0.0, 0.0, heading, max_speed, 1.0, dt, radius)


def test_closure_matches_the_flown_speed():
    out = patrol_after(_sample(10.0, 0.2, 4.0, 2.0, 1.0))
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(2.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.captured is False


def test_a_hold_closes_at_zero():
    out = patrol_after(_sample(3.0, 0.2, 5.0, 1.0, 4.0))
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.captured is True
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)


def test_arrival_closes_at_zero():
    out = patrol_after(_sample(10.0, 0.0, 5.0, 4.0, 1.0))
    assert out.x_m == pytest.approx(10.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.captured is True
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)
