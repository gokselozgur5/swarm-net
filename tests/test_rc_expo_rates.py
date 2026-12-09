"""Unit tests for rc_expo_rates."""

import math
import pytest

from swarm_net.rc_expo_rates import RcRateConfig, apply_rc_rates


def _default_cfg() -> RcRateConfig:
    return RcRateConfig(rc_rate_deg_s=200.0, expo=0.4, super_rate=0.7, deadband=0.05)


def test_deadband_zeroes_and_rescales_smoothly() -> None:
    cfg = _default_cfg()
    assert apply_rc_rates(0.04, cfg) == 0.0
    assert apply_rc_rates(-0.05, cfg) == 0.0
    just_outside = apply_rc_rates(0.06, cfg)
    assert 0.0 < just_outside < 5.0


def test_symmetric_cubic_expo_and_super_rate_at_full_deflection() -> None:
    cfg = _default_cfg()
    pos = apply_rc_rates(1.0, cfg)
    neg = apply_rc_rates(-1.0, cfg)
    expected = 200.0 / (1.0 - 0.7)
    assert math.isclose(pos, expected, rel_tol=1e-9)
    assert math.isclose(neg, -expected, rel_tol=1e-9)
    assert apply_rc_rates(1.5, cfg) == pos


def test_rejects_non_finite_and_invalid_config() -> None:
    cfg = _default_cfg()
    with pytest.raises(ValueError):
        apply_rc_rates(float("nan"), cfg)
    with pytest.raises(ValueError):
        apply_rc_rates(float("inf"), cfg)
    with pytest.raises(ValueError):
        apply_rc_rates(0.5, RcRateConfig(200.0, 0.4, 0.7, 1.0))
    with pytest.raises(ValueError):
        apply_rc_rates(0.5, RcRateConfig(200.0, -0.1, 0.7, 0.05))
    with pytest.raises(ValueError):
        apply_rc_rates(0.5, RcRateConfig(200.0, 0.4, 1.0, 0.05))
