"""Unit tests for the Python Stanley path tracker."""

import math
import pytest

from swarm_net.stanley_path_tracker import (
    StanleyConfig,
    compute_stanley_steer,
    validate_stanley_config,
    wrap_angle_rad,
)


def test_rejects_invalid_config_and_non_finite_inputs() -> None:
    with pytest.raises(ValueError):
        validate_stanley_config(StanleyConfig(cross_track_gain=0.0))
    with pytest.raises(ValueError):
        validate_stanley_config(StanleyConfig(softening_speed=-0.1))
    with pytest.raises(ValueError):
        validate_stanley_config(StanleyConfig(max_steer_rad=math.pi + 0.1))
    with pytest.raises(ValueError):
        compute_stanley_steer(StanleyConfig(), float("nan"), 0.0, 1.0)
    with pytest.raises(ValueError):
        compute_stanley_steer(StanleyConfig(), 0.0, float("inf"), 1.0)


def test_in_range_stanley_wrap_stays_exact() -> None:
    assert wrap_angle_rad(0.1) == 0.1
    assert wrap_angle_rad(-0.1) == -0.1
    assert wrap_angle_rad(math.pi) == math.pi
    assert wrap_angle_rad(-math.pi) == -math.pi
    assert wrap_angle_rad(0.1 + 2 * math.pi) != 0.1


def test_wrap_angle_rejects_non_finite_and_keeps_pi_bounds() -> None:
    with pytest.raises(ValueError, match="angle_rad must be finite"):
        wrap_angle_rad(float("nan"))
    with pytest.raises(ValueError, match="angle_rad must be finite"):
        wrap_angle_rad(float("inf"))
    assert wrap_angle_rad(math.pi) == math.pi
    assert wrap_angle_rad(-math.pi) == -math.pi
    assert wrap_angle_rad(0.0) == 0.0


def test_wraps_heading_applies_softening_feedforward_and_clamps() -> None:
    cfg = StanleyConfig(cross_track_gain=1.5, softening_speed=0.5, curvature_gain=0.2, max_steer_rad=0.6)
    assert math.isclose(wrap_angle_rad(2.5 * math.pi), 0.5 * math.pi, abs_tol=1e-12)
    steer = compute_stanley_steer(cfg, 0.1, 0.5, 2.5, 0.25)
    expected = 0.1 + math.atan2(0.75, 3.0) + 0.05
    assert math.isclose(steer, expected, abs_tol=1e-12)
    assert compute_stanley_steer(cfg, 0.5, 5.0, 0.0, 1.0) == cfg.max_steer_rad
    assert compute_stanley_steer(cfg, -0.5, -5.0, 0.0, -1.0) == -cfg.max_steer_rad
