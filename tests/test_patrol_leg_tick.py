"""Unit tests for patrol_leg_tick."""

import pytest

from swarm_net.patrol_leg_tick import LegTickInput, tick_patrol_leg
from swarm_net.patrol_track_step import TrackPose


def _tick(x: float, y: float, tx: float, ty: float, speed: float, dt: float) -> LegTickInput:
    return LegTickInput(
        pose=TrackPose(x_m=x, y_m=y),
        target=TrackPose(x_m=tx, y_m=ty),
        speed_mps=speed,
        dt_s=dt,
    )


def test_walks_and_reports_the_remaining_seconds() -> None:
    out = tick_patrol_leg(_tick(0.0, 0.0, 10.0, 0.0, 5.0, 1.0))
    assert out.pose.x_m == pytest.approx(5.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(5.0, abs=1e-12)
    assert out.reached is False
    assert out.eta_s == pytest.approx(1.0, abs=1e-12)


def test_arrival_reports_zero_seconds() -> None:
    out = tick_patrol_leg(_tick(8.0, 0.0, 10.0, 0.0, 5.0, 1.0))
    assert out.pose.x_m == pytest.approx(10.0, abs=1e-12)
    assert out.reached is True
    assert out.eta_s == 0.0


def test_stopped_short_of_the_target_is_an_error() -> None:
    with pytest.raises(ValueError, match="speed_mps must be > 0 when remaining_m > 0"):
        tick_patrol_leg(_tick(1.0, -2.0, 1.0, 4.0, 0.0, 1.0))
