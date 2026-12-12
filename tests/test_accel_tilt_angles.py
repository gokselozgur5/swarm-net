"""Unit tests for swarm_net.accel_tilt_angles."""

import math
import pytest

from swarm_net.accel_tilt_angles import AccelTiltConfig, estimate_accel_tilt


def test_level_stationary_returns_zero_angles_and_full_confidence() -> None:
    cfg = AccelTiltConfig()
    out = estimate_accel_tilt(0.0, 0.0, cfg.gravity_mps2, cfg)
    assert math.isclose(out.roll_rad, 0.0, abs_tol=1e-12)
    assert math.isclose(out.pitch_rad, 0.0, abs_tol=1e-12)
    assert out.is_static is True
    assert math.isclose(out.confidence, 1.0, abs_tol=1e-12)


def test_dynamic_accel_beyond_gate_zeroes_confidence() -> None:
    cfg = AccelTiltConfig()
    out = estimate_accel_tilt(0.0, 0.0, cfg.gravity_mps2 + 3.0, cfg)
    assert out.is_static is False
    assert out.confidence == 0.0


def test_rejects_invalid_inputs_and_config() -> None:
    with pytest.raises(ValueError):
        estimate_accel_tilt(float("nan"), 0.0, 9.8)
    with pytest.raises(ValueError):
        estimate_accel_tilt(0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        estimate_accel_tilt(0.0, 0.0, 9.8, AccelTiltConfig(gravity_mps2=-1.0))


def test_tiny_nonzero_accel_is_estimated() -> None:
    out = estimate_accel_tilt(1e-13, 0.0, 0.0)
    assert out.pitch_rad == pytest.approx(-math.pi / 2, abs=1e-9)
