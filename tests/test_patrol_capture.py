"""Unit tests for patrol_capture."""

import pytest

from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture


def _cap(x: float, y: float, tx: float, ty: float, radius: float) -> CaptureInput:
    return CaptureInput(
        pose=CapturePose(x_m=x, y_m=y),
        target=CapturePose(x_m=tx, y_m=ty),
        radius_m=radius,
    )


def test_on_the_circle_is_captured_without_moving() -> None:
    out = evaluate_capture(_cap(1.0, -2.0, 4.0, 2.0, 5.0))
    assert out.distance_m == pytest.approx(5.0, abs=1e-12)
    assert out.captured is True


def test_outside_the_radius_is_not_captured() -> None:
    out = evaluate_capture(_cap(0.0, 0.0, 3.0, 4.0, 4.9))
    assert out.distance_m == pytest.approx(5.0, abs=1e-12)
    assert out.captured is False


def test_rejects_non_positive_radius() -> None:
    with pytest.raises(ValueError, match="radius_m must be finite and > 0"):
        evaluate_capture(_cap(0.0, 0.0, 1.0, 0.0, 0.0))
