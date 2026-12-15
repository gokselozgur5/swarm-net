"""Unit tests for patrol_steer."""

import math
import pytest

from swarm_net.patrol_steer import SteerInput, patrol_steer


def _steer(x: float, y: float, tx: float, ty: float, hold: float, heading: float) -> SteerInput:
    return SteerInput(
        x_m=x,
        y_m=y,
        target_x_m=tx,
        target_y_m=ty,
        hold_rad=hold,
        heading_rad=heading,
    )


def test_error_is_the_short_turn_from_the_current_heading() -> None:
    out = patrol_steer(_steer(0.0, 0.0, 10.0, 0.0, 1.0, 0.1))
    assert out.aim_rad == pytest.approx(0.0, abs=1e-12)
    assert out.error_rad == pytest.approx(-0.1, abs=1e-12)


def test_north_of_a_nonzero_pose() -> None:
    out = patrol_steer(_steer(2.0, -3.0, 2.0, 1.0, 0.0, 0.0))
    assert out.aim_rad == pytest.approx(math.pi / 2.0, abs=1e-12)
    assert out.error_rad == pytest.approx(math.pi / 2.0, abs=1e-12)


def test_on_target_the_hold_is_the_aim() -> None:
    out = patrol_steer(_steer(4.0, 5.0, 4.0, 5.0, -0.3, 0.0))
    assert out.aim_rad == pytest.approx(-0.3, abs=1e-12)
    assert out.error_rad == pytest.approx(-0.3, abs=1e-12)


def test_rejects_a_non_finite_heading() -> None:
    with pytest.raises(ValueError, match="angle input must be finite"):
        patrol_steer(_steer(0.0, 0.0, 1.0, 0.0, 0.0, math.nan))


def test_in_range_steer_error_stays_exact() -> None:
    out_pos = patrol_steer(_steer(0.0, 0.0, 0.0, 0.0, 0.1, 0.0))
    assert out_pos.aim_rad == 0.1
    assert out_pos.error_rad == 0.1

    out_neg = patrol_steer(_steer(0.0, 0.0, 0.0, 0.0, -0.1, 0.0))
    assert out_neg.error_rad == -0.1

    out_pi = patrol_steer(_steer(0.0, 0.0, 0.0, 0.0, math.pi, 0.0))
    assert out_pi.error_rad == -math.pi
