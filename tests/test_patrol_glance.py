"""Parity tests for range and heading error from the current pose."""

import pytest

from swarm_net.patrol_glance import GlanceInput, patrol_glance


def _sample(tx, vx, heading, radius):
    return GlanceInput(0.0, 0.0, tx, 0.0, vx, 0.0, heading, 0.0, radius)


def test_reads_range_and_the_heading_error():
    out = patrol_glance(_sample(10.0, 4.0, 0.1, 1.0))
    assert out.distance_m == pytest.approx(10.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.captured is False
    assert out.eta_s == pytest.approx(2.5, abs=1e-12)
    assert out.aim_rad == pytest.approx(0.0, abs=1e-12)
    assert out.error_rad == pytest.approx(-0.1, abs=1e-12)


def test_a_capture_reports_zero_eta():
    out = patrol_glance(_sample(3.0, 0.0, 0.0, 4.0))
    assert out.captured is True
    assert out.distance_m == pytest.approx(3.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)
    assert out.eta_s == pytest.approx(0.0, abs=1e-12)
    assert out.error_rad == pytest.approx(0.0, abs=1e-12)


def test_stopped_outside_is_rejected():
    with pytest.raises(ValueError, match="speed_mps must be > 0 when remaining_m > 0"):
        patrol_glance(_sample(10.0, 0.0, 0.0, 1.0))
