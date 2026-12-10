"""Unit tests for patrol_watch."""

import pytest

from swarm_net.patrol_watch import WatchInput, watch_patrol


def _watch(x, y, tx, ty, speed, dt, radius) -> WatchInput:
    return WatchInput(
        x_m=x,
        y_m=y,
        target_x_m=tx,
        target_y_m=ty,
        speed_mps=speed,
        dt_s=dt,
        radius_m=radius,
    )


def test_inside_the_radius_holds_even_when_stopped() -> None:
    out = watch_patrol(_watch(0.0, 0.0, 3.0, 4.0, 0.0, 1.0, 5.1))
    assert out.x_m == 0.0
    assert out.distance_m == pytest.approx(5.0, abs=1e-12)
    assert out.captured is True
    assert out.eta_s == 0.0


def test_outside_steps_and_can_enter_with_time_left() -> None:
    out = watch_patrol(_watch(0.0, 0.0, 10.0, 0.0, 5.0, 1.0, 6.0))
    assert out.x_m == pytest.approx(5.0, abs=1e-12)
    assert out.distance_m == pytest.approx(5.0, abs=1e-12)
    assert out.captured is True
    assert out.eta_s == pytest.approx(1.0, abs=1e-12)


def test_stopped_outside_the_radius_is_an_error() -> None:
    with pytest.raises(ValueError, match="speed_mps must be > 0 when remaining_m > 0"):
        watch_patrol(_watch(0.0, 0.0, 10.0, 0.0, 0.0, 1.0, 1.0))
