"""Unit tests for patrol_yaw_step."""

import pytest

from swarm_net.patrol_yaw_step import YawStepInput, step_patrol_yaw


def _yaw(heading: float, error: float, rate: float, dt: float) -> YawStepInput:
    return YawStepInput(
        heading_rad=heading, error_rad=error, max_rate_rad_s=rate, dt_s=dt
    )


def test_small_error_is_applied_in_full() -> None:
    out = step_patrol_yaw(_yaw(0.0, 0.2, 1.0, 1.0))
    assert out.applied_rad == pytest.approx(0.2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.2, abs=1e-12)


def test_large_error_is_clamped_to_the_rate() -> None:
    out = step_patrol_yaw(_yaw(1.0, 2.0, 0.4, 0.5))
    assert out.applied_rad == pytest.approx(0.2, abs=1e-12)
    assert out.heading_rad == pytest.approx(1.2, abs=1e-12)


def test_rejects_a_non_positive_rate() -> None:
    with pytest.raises(ValueError, match="max_rate_rad_s must be finite and > 0"):
        step_patrol_yaw(_yaw(0.0, 0.1, 0.0, 1.0))
