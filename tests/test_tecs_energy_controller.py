"""Unit tests for the Python TECS energy controller."""

import math
import pytest

from swarm_net.tecs_energy_controller import TecsConfig, TecsEnergyController


def test_invalid_inputs_rejected() -> None:
    ctrl = TecsEnergyController(TecsConfig())
    with pytest.raises(ValueError):
        ctrl.update(0.0, 20.0, 0.0, 0.0, 0.1)
    with pytest.raises(ValueError):
        ctrl.update(20.0, -1.0, 0.0, 0.0, 0.1)
    with pytest.raises(ValueError):
        ctrl.update(20.0, 20.0, 0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        ctrl.update(math.nan, 20.0, 0.0, 0.0, 0.1)
    with pytest.raises(ValueError):
        ctrl.update(20.0, 20.0, math.inf, 0.0, 0.1)


def test_climb_increases_throttle_and_pitch() -> None:
    ctrl = TecsEnergyController()
    out = ctrl.update(20.0, 20.0, 0.0, 2.0, 0.1)
    assert out.throttle > 0.0
    assert out.pitch_rad > 0.0
    assert out.total_energy_rate_err > 0.0


def test_airspeed_increase_increases_throttle_and_lowers_pitch() -> None:
    ctrl = TecsEnergyController()
    out = ctrl.update(15.0, 25.0, 0.0, 0.0, 0.5)
    assert out.throttle > 0.0
    assert out.pitch_rad < 0.0


def test_reset_clears_integrators() -> None:
    ctrl = TecsEnergyController()
    ctrl.update(20.0, 20.0, 0.0, 2.0, 0.1)
    ctrl.reset()
    out = ctrl.update(20.0, 20.0, 0.0, 0.0, 0.1)
    assert out.throttle == 0.0
    assert out.pitch_rad == 0.0
