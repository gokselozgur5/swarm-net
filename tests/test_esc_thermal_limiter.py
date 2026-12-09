"""Unit tests for swarm_net.esc_thermal_limiter."""

import math
import pytest
from swarm_net.esc_thermal_limiter import EscThermalConfig, EscThermalLimiter


def _default_cfg(**overrides: float) -> EscThermalConfig:
    base = dict(
        r_ds_on_ohm=0.005,
        r_th_ja_c_per_w=2.0,
        c_th_j_per_c=5.0,
        t_derate_start_c=90.0,
        t_cutoff_c=120.0,
        t_recover_c=100.0,
        max_current_a=60.0,
    )
    base.update(overrides)
    return EscThermalConfig(**base)


def test_rejects_invalid_params_and_thresholds() -> None:
    with pytest.raises(ValueError):
        EscThermalLimiter(_default_cfg(r_th_ja_c_per_w=0.0), 25.0)
    with pytest.raises(ValueError):
        EscThermalLimiter(_default_cfg(r_th_ja_c_per_w=math.nan), 25.0)
    with pytest.raises(ValueError):
        EscThermalLimiter(_default_cfg(t_recover_c=125.0), 25.0)


def test_linear_derating_and_hysteretic_cutoff_recovery() -> None:
    lim = EscThermalLimiter(_default_cfg(), 25.0)
    assert lim.step(50.0, 25.0, 1.0) == 60.0
    for _ in range(40):
        lim.step(100.0, 25.0, 1.0)
    assert lim.is_cutoff_active
    assert lim.current_limit_a() == 0.0
    while lim.is_cutoff_active:
        lim.step(0.0, 25.0, 1.0)
    assert lim.junction_temp_c <= 100.0
    assert lim.current_limit_a() > 0.0


def test_rejects_invalid_step_inputs() -> None:
    lim = EscThermalLimiter(_default_cfg(), 25.0)
    with pytest.raises(ValueError):
        lim.step(10.0, 25.0, 0.0)
    with pytest.raises(ValueError):
        lim.step(math.inf, 25.0, 1.0)
