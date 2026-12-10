"""Parity tests for a glance followed by a yaw that leaves the pose alone."""

import pytest

from swarm_net.patrol_look import LookInput, patrol_look


def _sample(tx, vx, heading, rate, radius):
    return LookInput(0.0, 0.0, tx, 0.0, vx, 0.0, heading, 0.0, radius, rate, 1.0)


def test_a_small_error_turns_in_place():
    out = patrol_look(_sample(10.0, 4.0, 0.1, 1.0, 1.0))
    assert out.distance_m == pytest.approx(10.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.captured is False
    assert out.eta_s == pytest.approx(2.5, abs=1e-12)
    assert out.error_rad == pytest.approx(-0.1, abs=1e-12)
    assert out.applied_rad == pytest.approx(-0.1, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_capture_still_yaws_from_the_same_pose():
    out = patrol_look(_sample(0.0, 0.0, 0.0, 1.0, 1.0))
    assert out.captured is True
    assert out.distance_m == pytest.approx(0.0, abs=1e-12)
    assert out.eta_s == pytest.approx(0.0, abs=1e-12)
    assert out.aim_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_zero_rate_is_rejected():
    with pytest.raises(ValueError, match="max_rate_rad_s must be finite and > 0"):
        patrol_look(_sample(10.0, 4.0, 0.1, 0.0, 1.0))
