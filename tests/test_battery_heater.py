"""Unit tests for cold-weather LiPo pre-heat and thermal floor guard."""

import pytest

from swarm_net.battery_heater import (
    BatteryHeaterConfig,
    BatteryHeaterController,
    BatteryThermalTelemetry,
    HeaterControlMode,
    ThermalPhase,
    compute_bang_bang_duty,
    compute_cold_derating,
    evaluate_preflight_gate,
    step_heater_thermal_plant,
    validate_battery_heater_config,
)


def test_config_validation_rejects_invalid_bounds() -> None:
    validate_battery_heater_config(BatteryHeaterConfig())
    with pytest.raises(ValueError):
        validate_battery_heater_config(BatteryHeaterConfig(severe_cold_temp_c=15.0, derate_below_temp_c=10.0))
    with pytest.raises(ValueError):
        validate_battery_heater_config(BatteryHeaterConfig(preflight_min_temp_c=20.0, preflight_target_c=18.0))
    with pytest.raises(ValueError):
        validate_battery_heater_config(BatteryHeaterConfig(max_duty=1.5))
    with pytest.raises(ValueError):
        validate_battery_heater_config(BatteryHeaterConfig(min_heater_soc_pct=40.0, min_preflight_soc_pct=30.0))


def test_bang_bang_hysteresis_latch_and_release() -> None:
    duty_on, active = compute_bang_bang_duty(16.0, target_c=18.0, hysteresis_c=1.5, was_active=False, max_duty=0.8)
    assert duty_on == pytest.approx(0.8)
    assert active is True
    duty_hold, active_hold = compute_bang_bang_duty(17.2, target_c=18.0, hysteresis_c=1.5, was_active=active, max_duty=0.8)
    assert duty_hold == pytest.approx(0.8)
    assert active_hold is True
    duty_off, active_off = compute_bang_bang_duty(18.0, target_c=18.0, hysteresis_c=1.5, was_active=active_hold, max_duty=0.8)
    assert duty_off == pytest.approx(0.0)
    assert active_off is False
    duty_cool, active_cool = compute_bang_bang_duty(17.2, target_c=18.0, hysteresis_c=1.5, was_active=active_off, max_duty=0.8)
    assert duty_cool == pytest.approx(0.0)
    assert active_cool is False


def test_cold_derating_piecewise_linear_curve() -> None:
    cfg = BatteryHeaterConfig(derate_below_temp_c=10.0, severe_cold_temp_c=-10.0, min_derate_factor=0.2)
    assert compute_cold_derating(12.0, cfg) == pytest.approx(1.0)
    assert compute_cold_derating(10.0, cfg) == pytest.approx(1.0)
    assert compute_cold_derating(0.0, cfg) == pytest.approx(0.6)
    assert compute_cold_derating(-10.0, cfg) == pytest.approx(0.2)
    assert compute_cold_derating(-20.0, cfg) == pytest.approx(0.2)


def test_preflight_gate_checks_temp_cells_soc_and_eta() -> None:
    cfg = BatteryHeaterConfig(preflight_min_temp_c=12.0, min_cell_voltage_v=3.55, max_cell_spread_v=0.10)
    cold = BatteryThermalTelemetry(0.0, 2.0, -5.0, (3.80, 3.81, 3.80, 3.79), soc_pct=85.0)
    gate_cold = evaluate_preflight_gate(cold, cfg)
    assert gate_cold.ready is False
    assert "pack_below_preflight_min_temp" in gate_cold.reasons
    assert gate_cold.eta_to_ready_s is not None and gate_cold.eta_to_ready_s > 0.0

    bad_cells = BatteryThermalTelemetry(1.0, 15.0, 0.0, (3.85, 3.50, 3.84, 3.82), soc_pct=20.0)
    gate_bad = evaluate_preflight_gate(bad_cells, cfg)
    assert gate_bad.ready is False
    assert {"cell_under_voltage", "cell_imbalance_high", "soc_below_preflight_min"}.issubset(gate_bad.reasons)

    ready = BatteryThermalTelemetry(2.0, 14.0, -5.0, (3.88, 3.89, 3.87, 3.88), soc_pct=90.0)
    gate_ready = evaluate_preflight_gate(ready, cfg)
    assert gate_ready.ready is True
    assert gate_ready.eta_to_ready_s == 0.0
