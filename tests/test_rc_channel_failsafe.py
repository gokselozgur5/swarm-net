"""Unit tests for swarm_net.rc_channel_failsafe."""

import math
import pytest

from swarm_net.rc_channel_failsafe import (
    RcFailsafeConfig,
    evaluate_rc_failsafe,
    normalize_pwm,
    validate_config,
)


def test_rejects_invalid_config_and_non_finite_inputs() -> None:
    with pytest.raises(ValueError):
        validate_config(RcFailsafeConfig(pwm_min_us=2000.0, pwm_max_us=1000.0))
    with pytest.raises(ValueError):
        validate_config(RcFailsafeConfig(timeout_sec=0.0))
    with pytest.raises(ValueError):
        evaluate_rc_failsafe(RcFailsafeConfig(), math.nan, 1500.0, 1500.0, 1500.0, 0.1)


def test_triggers_throttle_failsafe_and_signal_timeout() -> None:
    cfg = RcFailsafeConfig()
    low = evaluate_rc_failsafe(cfg, 900.0, 1800.0, 1200.0, 1600.0, 0.1)
    assert low.in_failsafe is True
    assert low.reason == "throttle_failsafe"
    assert (low.throttle_norm, low.roll_norm, low.pitch_norm, low.yaw_norm) == (-1.0, 0.0, 0.0, 0.0)

    timeout = evaluate_rc_failsafe(cfg, 1500.0, 1800.0, 1200.0, 1600.0, 1.0)
    assert timeout.in_failsafe is True
    assert timeout.reason == "signal_timeout"


def test_normalizes_valid_channels_into_unit_range() -> None:
    cfg = RcFailsafeConfig()
    out = evaluate_rc_failsafe(cfg, 1500.0, 2000.0, 1000.0, 1500.0, 0.05)
    assert out.in_failsafe is False
    assert out.reason is None
    assert out.throttle_norm == pytest.approx(0.0)
    assert out.roll_norm == pytest.approx(1.0)
    assert out.pitch_norm == pytest.approx(-1.0)


def test_normalize_pwm_rejects_nan_and_keeps_finite_sticks() -> None:
    cfg = RcFailsafeConfig()
    with pytest.raises(ValueError, match="pwm_us must be finite"):
        normalize_pwm(float("nan"), cfg)
    assert normalize_pwm(1500.0, cfg) == pytest.approx(0.0)
    assert normalize_pwm(1000.0, cfg) == pytest.approx(-1.0)
    assert normalize_pwm(2000.0, cfg) == pytest.approx(1.0)
    assert normalize_pwm(2500.0, cfg) == pytest.approx(1.0)
