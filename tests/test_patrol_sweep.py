"""Parity tests for a stride followed by a glance from the pose just reached."""

import pytest

from swarm_net.patrol_sweep import SweepInput, patrol_sweep


def _sample(tx, heading, speed, rate, vx, radius):
    return SweepInput(0.0, 0.0, tx, 0.0, 0.0, heading, speed, rate, 1.0, vx, 0.0, radius)


def test_glances_from_the_pose_the_stride_reached():
    out = patrol_sweep(_sample(10.0, 0.2, 5.0, 1.0, 5.0, 1.0))
    assert out.x_m == pytest.approx(5.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(-0.2, abs=1e-12)
    assert out.remaining_m == pytest.approx(5.0, abs=1e-12)
    assert out.reached is False
    assert out.distance_m == pytest.approx(5.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(5.0, abs=1e-12)
    assert out.captured is False
    assert out.eta_s == pytest.approx(1.0, abs=1e-12)
    assert out.error_rad == pytest.approx(0.0, abs=1e-12)


def test_arrival_is_captured_with_zero_eta():
    out = patrol_sweep(_sample(4.0, 0.0, 5.0, 1.0, 0.0, 1.0))
    assert out.x_m == pytest.approx(4.0, abs=1e-12)
    assert out.reached is True
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.distance_m == pytest.approx(0.0, abs=1e-12)
    assert out.captured is True
    assert out.eta_s == pytest.approx(0.0, abs=1e-12)


def test_a_zero_rate_is_rejected():
    with pytest.raises(ValueError, match="max_rate_rad_s must be finite and > 0"):
        patrol_sweep(_sample(10.0, 0.2, 5.0, 0.0, 5.0, 1.0))
