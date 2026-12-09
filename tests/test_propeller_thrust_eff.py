"""Unit tests for propeller_thrust_eff."""

import math
import pytest

from swarm_net.propeller_thrust_eff import (
    PropellerConfig,
    PropellerState,
    estimate_propeller_performance,
)


def test_nominal_cruise_estimate() -> None:
    cfg = PropellerConfig(diameter_m=0.5, ct=0.1, cp=0.05)
    state = PropellerState(rpm=6000.0, airspeed_mps=25.0, air_density_kg_m3=1.225)
    est = estimate_propeller_performance(cfg, state)
    assert math.isclose(est.advance_ratio, 0.5, rel_tol=1e-9)
    assert math.isclose(est.thrust_n, 76.5625, rel_tol=1e-6)
    assert math.isclose(est.shaft_power_w, 1914.0625, rel_tol=1e-5)
    assert math.isclose(est.efficiency, 1.0, rel_tol=1e-9)


def test_static_hover_zero_airspeed() -> None:
    cfg = PropellerConfig(diameter_m=0.5, ct=0.1, cp=0.05)
    state = PropellerState(rpm=3000.0, airspeed_mps=0.0, air_density_kg_m3=1.225)
    est = estimate_propeller_performance(cfg, state)
    assert est.advance_ratio == 0.0
    assert est.efficiency == 0.0
    assert est.thrust_n > 0.0


@pytest.mark.parametrize(
    "cfg,state",
    [
        (PropellerConfig(0.0, 0.1, 0.05), PropellerState(3000.0, 10.0, 1.225)),
        (PropellerConfig(math.inf, 0.1, 0.05), PropellerState(3000.0, 10.0, 1.225)),
        (PropellerConfig(0.5, 0.1, 0.05), PropellerState(0.0, 10.0, 1.225)),
        (PropellerConfig(0.5, 0.1, 0.05), PropellerState(3000.0, 10.0, math.nan)),
        (PropellerConfig(0.5, 0.1, 0.05), PropellerState(3000.0, -1.0, 1.225)),
        (PropellerConfig(0.5, 0.1, 0.0), PropellerState(3000.0, 10.0, 1.225)),
    ],
)
def test_invalid_inputs_raise_value_error(cfg: PropellerConfig, state: PropellerState) -> None:
    with pytest.raises(ValueError):
        estimate_propeller_performance(cfg, state)
