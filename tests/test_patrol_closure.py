"""Unit tests for patrol_closure."""

import math
import pytest

from swarm_net.patrol_closure import ClosureInput, ClosurePose, evaluate_closure


def _sample(x: float, y: float, tx: float, ty: float, vx: float, vy: float) -> ClosureInput:
    return ClosureInput(
        pose=ClosurePose(x_m=x, y_m=y),
        target=ClosurePose(x_m=tx, y_m=ty),
        vx_mps=vx,
        vy_mps=vy,
    )


def test_closing_speed_is_the_component_toward_the_target() -> None:
    out = evaluate_closure(_sample(1.0, -2.0, 11.0, -2.0, 4.0, 3.0))
    assert out.distance_m == pytest.approx(10.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)


def test_opening_velocity_is_negative() -> None:
    out = evaluate_closure(_sample(0.0, 0.0, 10.0, 0.0, -2.0, 0.0))
    assert out.closure_mps == pytest.approx(-2.0, abs=1e-12)


def test_already_there_reports_zero_without_moving() -> None:
    out = evaluate_closure(_sample(3.0, 4.0, 3.0, 4.0, 5.0, -1.0))
    assert out.distance_m == 0.0
    assert out.closure_mps == 0.0


def test_rejects_non_finite_velocity() -> None:
    with pytest.raises(ValueError, match="velocity must be finite"):
        evaluate_closure(_sample(0.0, 0.0, 1.0, 0.0, math.nan, 0.0))
