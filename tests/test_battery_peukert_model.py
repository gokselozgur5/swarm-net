"""Unit tests for swarm_net.battery_peukert_model."""

import math
import pytest

from swarm_net.battery_peukert_model import PeukertBatteryConfig


def test_rejects_invalid_config_and_inputs() -> None:
    with pytest.raises(ValueError):
        PeukertBatteryConfig(0.0, 1.0, 1.1)
    with pytest.raises(ValueError):
        PeukertBatteryConfig(10.0, math.nan, 1.1)
    with pytest.raises(ValueError):
        PeukertBatteryConfig(10.0, 1.0, 0.99)

    cfg = PeukertBatteryConfig(10.0, 1.0, 1.2)
    with pytest.raises(ValueError):
        cfg.effective_capacity_ah(-1.0)
    with pytest.raises(ValueError):
        cfg.estimate_runtime(5.0, 1.1)


def test_computes_peukert_derating_and_runtime() -> None:
    cfg = PeukertBatteryConfig(10.0, 1.0, 1.2)
    at_rated = cfg.estimate_runtime(10.0, 1.0)
    assert math.isclose(at_rated.effective_capacity_ah, 10.0, rel_tol=1e-9)
    assert math.isclose(at_rated.remaining_hours, 1.0, rel_tol=1e-9)

    high_rate = cfg.estimate_runtime(20.0, 0.5)
    expected_cap = 10.0 * (0.5**0.2)
    assert math.isclose(high_rate.effective_capacity_ah, expected_cap, rel_tol=1e-9)
    assert math.isclose(
        high_rate.remaining_seconds,
        (expected_cap / 20.0) * 0.5 * 3600.0,
        rel_tol=1e-9,
    )
