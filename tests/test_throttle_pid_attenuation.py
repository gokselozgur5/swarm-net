"""Unit tests for piecewise-linear Throttle PID Attenuation (TPA)."""

import math
import pytest
from swarm_net.throttle_pid_attenuation import TpaConfig, apply_tpa, tpa_multiplier


def test_below_breakpoint_returns_unity() -> None:
    cfg = TpaConfig(breakpoint=0.65, rate=0.35)
    assert tpa_multiplier(0.0, cfg) == pytest.approx(1.0)
    assert tpa_multiplier(0.65, cfg) == pytest.approx(1.0)


def test_above_breakpoint_scales_linearly() -> None:
    cfg = TpaConfig(breakpoint=0.5, rate=0.4)
    assert tpa_multiplier(0.75, cfg) == pytest.approx(0.8)
    assert tpa_multiplier(1.0, cfg) == pytest.approx(0.6)


def test_apply_tpa_scales_d_only_by_default() -> None:
    cfg = TpaConfig(breakpoint=0.5, rate=0.5)
    scaled = apply_tpa(10.0, 4.0, 2.0, 1.0, cfg)
    assert scaled.multiplier == pytest.approx(0.5)
    assert scaled.p == pytest.approx(10.0)
    assert scaled.i == pytest.approx(4.0)
    assert scaled.d == pytest.approx(1.0)


def test_rejects_non_finite_and_out_of_range() -> None:
    with pytest.raises(ValueError):
        tpa_multiplier(0.5, TpaConfig(breakpoint=math.nan))
    with pytest.raises(ValueError):
        tpa_multiplier(0.5, TpaConfig(rate=1.1))
    with pytest.raises(ValueError):
        tpa_multiplier(-0.05)
    with pytest.raises(ValueError):
        apply_tpa(math.inf, 1.0, 1.0, 0.5)


def test_near_full_breakpoint_still_attenuates() -> None:
    cfg = TpaConfig(breakpoint=1.0 - 1e-13, rate=1.0)
    assert tpa_multiplier(1.0, cfg) == pytest.approx(0.0, abs=1e-12)
