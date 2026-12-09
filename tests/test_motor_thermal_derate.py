"""Unit tests for swarm_net.motor_thermal_derate."""

import math
import pytest

from swarm_net.motor_thermal_derate import MotorThermalModel, ThermalConfig


def test_rejects_non_finite_and_negative_dt() -> None:
    model = MotorThermalModel(ThermalConfig(), initial_temp_c=25.0)
    with pytest.raises(ValueError):
        model.step(math.nan, 25.0, 0.1, 1.0)
    with pytest.raises(ValueError):
        model.step(10.0, math.inf, 0.1, 1.0)
    with pytest.raises(ValueError):
        model.step(10.0, 25.0, -0.01, 1.0)
    with pytest.raises(ValueError):
        MotorThermalModel(ThermalConfig(), initial_temp_c=math.nan)


def test_heats_up_and_derates_smoothly() -> None:
    cfg = ThermalConfig()
    model = MotorThermalModel(cfg, initial_temp_c=25.0)
    assert math.isclose(model.derate_factor(), 1.0, rel_tol=1e-12)
    for _ in range(400):
        model.step(35.0, 25.0, 0.5, 1.0)
    assert model.temp_c > cfg.t_derate_start_c
    limited = model.step(35.0, 25.0, 0.5, 0.8)
    assert 0.8 * cfg.min_derate_factor <= limited < 0.8


def test_clamps_at_min_derate_above_full_temp() -> None:
    cfg = ThermalConfig()
    model = MotorThermalModel(cfg, initial_temp_c=140.0)
    assert math.isclose(model.derate_factor(), cfg.min_derate_factor, rel_tol=1e-12)
