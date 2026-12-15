"""Unit tests for the discrete Tustin lead-lag phase compensator."""

import math
import pytest

from swarm_net.lead_lag_compensator import LeadLagCompensator, LeadLagConfig


def _default_cfg() -> LeadLagConfig:
    return LeadLagConfig(tau_zero=0.2, tau_pole=0.05, dc_gain=2.0, dt=0.01)


def test_rejects_invalid_config_and_input() -> None:
    with pytest.raises(ValueError, match="tau_zero"):
        LeadLagCompensator(LeadLagConfig(0.0, 0.05, 2.0, 0.01))
    with pytest.raises(ValueError, match="tau_pole"):
        LeadLagCompensator(LeadLagConfig(0.2, math.nan, 2.0, 0.01))
    with pytest.raises(ValueError, match="dc_gain"):
        LeadLagCompensator(LeadLagConfig(0.2, 0.05, -1.0, 0.01))
    with pytest.raises(ValueError, match="dt"):
        LeadLagCompensator(LeadLagConfig(0.2, 0.05, 2.0, math.inf))

    comp = LeadLagCompensator(_default_cfg())
    with pytest.raises(ValueError, match="finite"):
        comp.step(math.nan)


def test_lead_step_response_dc_gain_and_reset() -> None:
    comp = LeadLagCompensator(_default_cfg())
    assert math.isclose(comp.dc_gain(), 2.0, rel_tol=0.0, abs_tol=1e-12)

    first = comp.step(1.0)
    assert first > 2.0

    y = first
    for _ in range(200):
        y = comp.step(1.0)
    assert math.isclose(y, 2.0, rel_tol=0.0, abs_tol=1e-6)

    comp.reset()
    assert math.isclose(comp.step(1.0), first, rel_tol=0.0, abs_tol=1e-12)


def test_dc_gain_matches_configured_gain() -> None:
    comp_1 = LeadLagCompensator(
        LeadLagConfig(tau_zero=0.1, tau_pole=0.2, dc_gain=1.0, dt=0.01)
    )
    assert comp_1.dc_gain() == 1.0

    comp_05 = LeadLagCompensator(
        LeadLagConfig(tau_zero=1.0, tau_pole=2.0, dc_gain=0.5, dt=0.1)
    )
    assert comp_05.dc_gain() == 0.5

    comp_2 = LeadLagCompensator(
        LeadLagConfig(tau_zero=0.5, tau_pole=0.5, dc_gain=2.0, dt=0.05)
    )
    assert comp_2.dc_gain() == 2.0
