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


def test_non_finite_bang_bang_temperature_raises() -> None:
    with pytest.raises(ValueError):
        compute_bang_bang_duty(float("nan"), 10.0, 1.0, False)
    assert compute_bang_bang_duty(0.0, 10.0, 1.0, False) == (1.0, True)
    assert compute_bang_bang_duty(10.0, 10.0, 1.0, True) == (0.0, False)


def test_non_finite_bang_bang_hysteresis_raises() -> None:
    with pytest.raises(ValueError):
        compute_bang_bang_duty(0.0, 10.0, float("nan"), False)
    assert compute_bang_bang_duty(0.0, 10.0, 1.0, False) == (1.0, True)


def test_non_finite_bang_bang_target_raises() -> None:
    with pytest.raises(ValueError):
        compute_bang_bang_duty(0.0, float("nan"), 1.0, False)
    assert compute_bang_bang_duty(0.0, 10.0, 1.0, False) == (1.0, True)


def test_non_finite_bang_bang_max_duty_raises() -> None:
    with pytest.raises(ValueError):
        compute_bang_bang_duty(0.0, 10.0, 1.0, False, float("nan"))
    assert compute_bang_bang_duty(0.0, 10.0, 1.0, False, 1.0) == (1.0, True)
    assert compute_bang_bang_duty(0.0, 10.0, 1.0, False, 0.5) == (0.5, True)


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


@pytest.mark.parametrize("pack_temp_c", [35.0, 35.1])
def test_over_temp_cutout_blocks_readiness(pack_temp_c: float) -> None:
    cfg = BatteryHeaterConfig()
    cells = (3.88, 3.89, 3.87, 3.88)
    hot = BatteryThermalTelemetry(1.0, pack_temp_c, 20.0, cells, soc_pct=90.0)
    gate = evaluate_preflight_gate(hot, cfg)
    cmd = BatteryHeaterController(cfg).step(hot)
    assert gate.ready is False and cmd.preflight.ready is False
    assert "over_temp_cutout" in gate.reasons
    assert "over_temp_cutout" in cmd.reasons
    assert cmd.phase == ThermalPhase.CUTOUT
    assert cmd.heater_duty == 0.0 and cmd.heater_power_w == 0.0
    assert gate.eta_to_ready_s != 0.0 and cmd.preflight.eta_to_ready_s != 0.0

    safe = BatteryThermalTelemetry(1.0, 14.0, 20.0, cells, soc_pct=90.0)
    safe_gate = evaluate_preflight_gate(safe, cfg)
    safe_cmd = BatteryHeaterController(cfg).step(safe)
    assert safe_gate.ready is True and safe_cmd.preflight.ready is True
    assert "over_temp_cutout" not in safe_gate.reasons


def test_pid_preflight_warmup_reaches_ready_phase() -> None:
    cfg = BatteryHeaterConfig(preflight_min_temp_c=12.0, preflight_target_c=18.0, max_heater_power_w=120.0, heat_capacity_j_per_k=300.0)
    ctrl = BatteryHeaterController(cfg)
    temp_c = 0.0
    cmd = None
    for step_idx in range(40):
        cmd = ctrl.step(BatteryThermalTelemetry(float(step_idx), temp_c, -5.0, (3.85, 3.86, 3.85, 3.84), soc_pct=90.0))
        temp_c = step_heater_thermal_plant(temp_c, -5.0, cmd.heater_power_w, 1.0, cfg)
    assert cmd is not None
    assert cmd.phase == ThermalPhase.READY
    assert cmd.preflight.ready is True
    assert temp_c >= cfg.preflight_min_temp_c


def test_inflight_floor_derating_cutout_and_reset() -> None:
    cfg = BatteryHeaterConfig(inflight_floor_c=10.0, derate_below_temp_c=10.0, severe_cold_temp_c=-5.0, min_derate_factor=0.25, nominal_max_discharge_c=20.0)
    ctrl = BatteryHeaterController(cfg)
    cold_flight = ctrl.step(BatteryThermalTelemetry(1.0, 4.0, -10.0, (3.75, 3.74, 3.75, 3.76), soc_pct=60.0, in_flight=True), mode=HeaterControlMode.BANG_BANG)
    assert cold_flight.phase == ThermalPhase.IN_FLIGHT_FLOOR
    assert cold_flight.heater_duty == pytest.approx(1.0)
    assert cold_flight.derate_factor == pytest.approx(0.7)
    assert cold_flight.max_discharge_c == pytest.approx(14.0)
    assert "inflight_cold_derating" in cold_flight.reasons

    severe = ctrl.step(BatteryThermalTelemetry(2.0, -6.0, -15.0, (3.65, 3.66, 3.65, 3.64), soc_pct=50.0, in_flight=True))
    assert severe.phase == ThermalPhase.CRITICAL_COLD
    assert severe.derate_factor == pytest.approx(0.25)

    low_soc = ctrl.step(BatteryThermalTelemetry(3.0, 2.0, -10.0, (3.45, 3.45, 3.45, 3.45), soc_pct=10.0, in_flight=True))
    assert low_soc.phase == ThermalPhase.CUTOUT
    assert low_soc.heater_duty == 0.0
    assert "low_soc_heater_cutout" in low_soc.reasons

    with pytest.raises(ValueError):
        ctrl.step(BatteryThermalTelemetry(3.0, 5.0, 0.0, (3.80, 3.80), soc_pct=50.0))
    ctrl.reset()
    assert ctrl.last_duty == 0.0 and ctrl.integral == 0.0 and ctrl.bang_bang_active is False


def test_non_finite_inputs_raise_value_error() -> None:
    with pytest.raises(ValueError):
        compute_cold_derating(float("nan"))
    with pytest.raises(ValueError):
        step_heater_thermal_plant(10.0, 0.0, 20.0, float("nan"))
    with pytest.raises(ValueError):
        step_heater_thermal_plant(float("inf"), 0.0, 20.0, 1.0)
