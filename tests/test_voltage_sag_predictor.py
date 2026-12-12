"""Unit tests for swarm_net.voltage_sag_predictor."""

import math
import pytest

from swarm_net.voltage_sag_predictor import SagConfig, predict_sag


def test_nominal_burst_no_brownout() -> None:
    pred = predict_sag(22.2, 40.0)
    assert math.isclose(pred.voltage_drop_v, 1.0, rel_tol=1e-9)
    assert math.isclose(pred.predicted_voltage_v, 21.2, rel_tol=1e-9)
    assert not pred.brownout_risk
    assert math.isclose(pred.safe_throttle_cap, 1.0, rel_tol=1e-9)


def test_heavy_burst_triggers_brownout_and_caps_throttle() -> None:
    pred = predict_sag(20.6, 80.0)
    assert math.isclose(pred.predicted_voltage_v, 18.6, rel_tol=1e-9)
    assert pred.brownout_risk
    assert math.isclose(pred.safe_throttle_cap, 0.4, rel_tol=1e-9)


def test_rejects_non_finite_and_negative_inputs() -> None:
    with pytest.raises(ValueError):
        predict_sag(float("nan"), 10.0)
    with pytest.raises(ValueError):
        predict_sag(22.0, float("inf"))
    with pytest.raises(ValueError):
        predict_sag(-1.0, 10.0)
    with pytest.raises(ValueError):
        predict_sag(22.0, -5.0)


def test_rejects_invalid_config() -> None:
    with pytest.raises(ValueError):
        predict_sag(22.0, 10.0, SagConfig(cell_count=0))
    with pytest.raises(ValueError):
        predict_sag(22.0, 10.0, SagConfig(internal_resistance_ohm=-0.01))


def test_nan_cell_count_rejected_finite_cap_locked() -> None:
    assert predict_sag(20.0, 0.0).safe_throttle_cap == 0.10000000000000142
    with pytest.raises(ValueError):
        predict_sag(20.0, 0.0, SagConfig(cell_count=float("nan")))
