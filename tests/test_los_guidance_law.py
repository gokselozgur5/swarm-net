"""Unit tests for Fossen ILOS guidance law."""

import math
import pytest

from swarm_net.los_guidance_law import IlosGuidance, LosGuidanceConfig, wrap_pi


def test_config_and_step_validation() -> None:
    with pytest.raises(ValueError):
        LosGuidanceConfig(lookahead_m=0.0)
    with pytest.raises(ValueError):
        LosGuidanceConfig(lookahead_m=float("nan"))
    with pytest.raises(ValueError):
        LosGuidanceConfig(lookahead_m=10.0, kappa=-0.1)
    with pytest.raises(ValueError):
        LosGuidanceConfig(lookahead_m=10.0, max_integral_m=-1.0)

    guidance = IlosGuidance(LosGuidanceConfig(lookahead_m=10.0, kappa=0.5, max_integral_m=4.0))
    with pytest.raises(ValueError):
        guidance.step(1.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        guidance.step(float("inf"), 0.0, 0.1)


def test_integral_anti_windup_and_reset() -> None:
    guidance = IlosGuidance(LosGuidanceConfig(lookahead_m=10.0, kappa=0.5, max_integral_m=4.0))
    assert math.isclose(guidance.step(0.0, 0.5, 0.1), 0.5, abs_tol=1e-12)
    for _ in range(200):
        chi = guidance.step(20.0, 0.0, 0.5)
        assert chi < 0.0
    assert math.isclose(guidance.y_int_m, 4.0, abs_tol=1e-12)
    guidance.reset()
    assert guidance.y_int_m == 0.0


def test_wrap_pi_range() -> None:
    assert math.isclose(wrap_pi(3.5 * math.pi), -0.5 * math.pi, abs_tol=1e-12)


def test_wrap_pi_next_below_minus_pi() -> None:
    below = math.nextafter(-math.pi, -math.inf)
    wrapped = wrap_pi(below)
    assert -math.pi <= wrapped < math.pi
    assert wrap_pi(-math.pi) == -math.pi


def test_zero_crosstrack_keeps_path_angle() -> None:
    guidance = IlosGuidance(LosGuidanceConfig(lookahead_m=10.0))
    assert guidance.step(0.0, 0.1, 1.0) == 0.1
    assert guidance.step(0.0, -0.1, 1.0) == -0.1
    assert guidance.step(0.0, math.pi, 1.0) == -math.pi
    assert guidance.step(1.0, 0.0, 1.0) != 0.0
