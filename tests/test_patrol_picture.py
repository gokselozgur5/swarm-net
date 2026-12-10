"""Unit tests for patrol_picture."""

import pytest

from swarm_net.patrol_picture import PictureInput, patrol_picture


def _pic(tx: float, vx: float, vy: float, radius: float) -> PictureInput:
    return PictureInput(
        x_m=0.0,
        y_m=0.0,
        target_x_m=tx,
        target_y_m=0.0,
        vx_mps=vx,
        vy_mps=vy,
        radius_m=radius,
    )


def test_reports_closure_and_eta_from_here() -> None:
    out = patrol_picture(_pic(10.0, 4.0, 0.0, 1.0))
    assert out.distance_m == pytest.approx(10.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.captured is False
    assert out.eta_s == pytest.approx(2.5, abs=1e-12)


def test_inside_the_radius_has_zero_eta_while_stopped() -> None:
    out = patrol_picture(_pic(3.0, 0.0, 0.0, 4.0))
    assert out.captured is True
    assert out.eta_s == 0.0
    assert out.distance_m == pytest.approx(3.0, abs=1e-12)


def test_stopped_outside_is_an_error() -> None:
    with pytest.raises(ValueError, match="speed_mps must be > 0 when remaining_m > 0"):
        patrol_picture(_pic(10.0, 0.0, 0.0, 1.0))
