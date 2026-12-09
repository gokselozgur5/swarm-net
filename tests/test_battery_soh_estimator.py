"""Unit tests for swarm_net.battery_soh_estimator."""

import math
import pytest

from swarm_net.battery_soh_estimator import BatterySohConfig, BatterySohEstimator


def test_fresh_battery_soh() -> None:
    est = BatterySohEstimator()
    res = est.estimate(5000.0, 12.0, 0.0)
    assert math.isclose(res.soh_combined, 1.0, rel_tol=1e-9)
    assert res.end_of_life is False


def test_degraded_battery_eol() -> None:
    est = BatterySohEstimator(BatterySohConfig())
    res = est.estimate(3500.0, 24.0, 300.0)
    assert res.soh_combined < 0.80
    assert res.end_of_life is True
    assert res.estimated_rint_mohm >= 24.0


def test_rejects_nan_inf_and_negative() -> None:
    est = BatterySohEstimator()
    with pytest.raises(ValueError):
        est.estimate(float("nan"), 12.0, 10.0)
    with pytest.raises(ValueError):
        est.estimate(5000.0, -1.0, 10.0)
    with pytest.raises(ValueError):
        est.estimate(5000.0, 12.0, float("inf"))
