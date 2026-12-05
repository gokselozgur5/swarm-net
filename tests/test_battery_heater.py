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
