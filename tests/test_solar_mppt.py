"""Unit tests for solar fixed-wing MPPT tracker and net energy balance."""

import math

import pytest

from swarm_net.solar_mppt import (
    BatteryPackState,
    EnduranceMode,
    LoadProfile,
    MPPTConfig,
    MissionSolarSegment,
    PerturbObserveMPPT,
    SolarIrradiance,
    SolarPanelConfig,
    WingAttitude,
    cell_temperature_c,
    estimate_net_energy_balance,
    estimate_poa_irradiance_wm2,
    estimate_solar_power_w,
    forecast_mission_energy,
    pv_power_at_voltage,
    solar_incidence_cos,
    validate_mppt_config,
    validate_solar_irradiance,
    validate_solar_panel_config,
)


def test_config_and_irradiance_validation() -> None:
    validate_solar_panel_config(SolarPanelConfig())
    validate_mppt_config(MPPTConfig())
    validate_solar_irradiance(SolarIrradiance(800.0, 120.0, 180.0, 45.0))
    with pytest.raises(ValueError):
        validate_solar_panel_config(SolarPanelConfig(wing_area_m2=0.0))
    with pytest.raises(ValueError):
        validate_mppt_config(MPPTConfig(v_min=18.0, v_mp_init=15.0))
    with pytest.raises(ValueError):
        validate_solar_irradiance(SolarIrradiance(-10.0, 50.0, 120.0, 30.0))


def test_wing_attitude_solar_incidence() -> None:
    assert solar_incidence_cos(WingAttitude(), 180.0, 90.0) == pytest.approx(1.0)
    assert solar_incidence_cos(WingAttitude(), 180.0, -5.0) == 0.0
    level_east = solar_incidence_cos(WingAttitude(0.0, 0.0, 0.0), 90.0, 30.0)
    banked_east = solar_incidence_cos(WingAttitude(30.0, 0.0, 0.0), 90.0, 30.0)
    assert banked_east > level_east
    assert banked_east == pytest.approx(math.cos(math.radians(30.0)))


def test_poa_irradiance_thermal_derating_and_pv_curve() -> None:
    clear_noon = SolarIrradiance(850.0, 120.0, 180.0, 90.0, ambient_temp_c=20.0, cloud_factor=1.0)
    poa_clear = estimate_poa_irradiance_wm2(clear_noon, WingAttitude())
    assert poa_clear == pytest.approx(970.0)
    overcast = SolarIrradiance(850.0, 120.0, 180.0, 90.0, ambient_temp_c=20.0, cloud_factor=0.35)
    assert estimate_poa_irradiance_wm2(overcast, WingAttitude()) == pytest.approx(970.0 * 0.35)
    assert cell_temperature_c(25.0, 800.0, noct_temp_c=45.0) == pytest.approx(50.0)
    cool_irr = SolarIrradiance(900.0, 100.0, 180.0, 90.0, ambient_temp_c=5.0)
    hot_irr = SolarIrradiance(900.0, 100.0, 180.0, 90.0, ambient_temp_c=45.0)
    p_cool = estimate_solar_power_w(cool_irr)
    p_hot = estimate_solar_power_w(hot_irr)
    assert p_cool > p_hot > 0.0
    assert pv_power_at_voltage(17.5, 180.0, 17.5, 21.6) == pytest.approx(180.0)
    assert pv_power_at_voltage(0.0, 180.0, 17.5, 21.6) == 0.0
    assert pv_power_at_voltage(22.0, 180.0, 17.5, 21.6) == 0.0
    assert pv_power_at_voltage(14.0, 180.0, 17.5, 21.6) < 180.0
    assert pv_power_at_voltage(20.0, 180.0, 17.5, 21.6) < 180.0


def test_estimate_solar_power_w_rejects_thermal_derate_below_floor() -> None:
    def irr(ambient: float) -> SolarIrradiance:
        return SolarIrradiance(800.0, 0.0, 180.0, 90.0, ambient_temp_c=ambient)

    assert estimate_solar_power_w(irr(224.0)) == pytest.approx(17.923276799999996)
    with pytest.raises(ValueError, match="thermal derate must be at least 0.1"):
        estimate_solar_power_w(irr(225.0))


def test_estimate_poa_irradiance_wm2_rejects_non_finite_albedo() -> None:
    irr = SolarIrradiance(1000.0, 0.0, 0.0, 90.0)
    att = WingAttitude(roll_deg=90.0)
    assert estimate_poa_irradiance_wm2(irr, att, 0.15) == 75.00000000000004
    with pytest.raises(ValueError):
        estimate_poa_irradiance_wm2(irr, att, float("nan"))


def test_cell_temperature_c_rejects_non_finite_poa() -> None:
    assert cell_temperature_c(20.0, 800.0) == 45.0
    with pytest.raises(ValueError):
        cell_temperature_c(20.0, float("nan"))


def test_cell_temperature_c_rejects_non_finite_ambient() -> None:
    assert cell_temperature_c(20.0, 800.0) == 45.0
    with pytest.raises(ValueError):
        cell_temperature_c(float("nan"), 800.0)


def test_cell_temperature_c_rejects_non_finite_noct() -> None:
    assert cell_temperature_c(20.0, 800.0) == 45.0
    with pytest.raises(ValueError):
        cell_temperature_c(20.0, 800.0, float("nan"))


def test_pv_power_at_voltage_rejects_non_finite_v_oc() -> None:
    assert pv_power_at_voltage(17.5, 100.0, 17.5, 21.6) == 100.0
    with pytest.raises(ValueError):
        pv_power_at_voltage(17.5, 100.0, 17.5, float("nan"))


def test_pv_power_at_voltage_rejects_non_finite_v_pv() -> None:
    assert pv_power_at_voltage(17.5, 100.0, 17.5, 21.6) == 100.0
    with pytest.raises(ValueError):
        pv_power_at_voltage(float("nan"), 100.0, 17.5, 21.6)


def test_pv_power_at_voltage_rejects_non_finite_v_mp() -> None:
    assert pv_power_at_voltage(17.5, 100.0, 17.5, 21.6) == 100.0
    with pytest.raises(ValueError):
        pv_power_at_voltage(17.5, 100.0, float("nan"), 21.6)


def test_pv_power_at_voltage_rejects_non_finite_p_mpp() -> None:
    assert pv_power_at_voltage(17.5, 100.0, 17.5, 21.6) == 100.0
    with pytest.raises(ValueError):
        pv_power_at_voltage(17.5, float("nan"), 17.5, 21.6)


def _run_mppt_loop(start_v: float, p_mpp: float, v_mp: float, v_oc: float, steps: int = 35) -> tuple[float, float]:
    cfg = MPPTConfig(v_oc_nominal=v_oc, v_mp_init=start_v, v_min=10.0, v_max=24.0, step_v=0.25, hysteresis_w=0.05)
    tracker = PerturbObserveMPPT(cfg)
    v = start_v
    last_p = 0.0
    for _ in range(steps):
        p = pv_power_at_voltage(v, p_mpp, v_mp, v_oc)
        cmd = tracker.step(v, p / v if v > 0.0 else 0.0)
        v, last_p = cmd.target_voltage_v, cmd.measured_power_w
    return v, last_p


def test_mppt_perturb_observe_convergence_and_standby() -> None:
    v_low, p_low = _run_mppt_loop(13.0, 200.0, 17.8, 22.0)
    assert abs(v_low - 17.8) <= 0.6
    assert p_low >= 190.0
    v_high, p_high = _run_mppt_loop(20.5, 200.0, 17.8, 22.0)
    assert abs(v_high - 17.8) <= 0.6
    assert p_high >= 190.0
    tracker = PerturbObserveMPPT(MPPTConfig(min_power_w=1.0))
    idle = tracker.step(17.5, 0.01)
    assert not idle.active and not idle.tracking_locked and idle.delta_v == 0.0
    with pytest.raises(ValueError):
        tracker.step(-1.0, 1.0)


def test_net_energy_balance_modes_and_endurance() -> None:
    batt = BatteryPackState(stored_wh=120.0, capacity_wh=200.0, reserve_wh=20.0, charge_efficiency=0.9)
    load = LoadProfile(propulsion_w=80.0, avionics_w=15.0, payload_w=5.0)
    surplus = estimate_net_energy_balance(150.0, load, batt)
    assert surplus.mode is EnduranceMode.NET_SURPLUS
    assert surplus.net_power_w == pytest.approx(50.0)
    assert surplus.battery_rate_wh_per_h == pytest.approx(45.0)
    assert math.isinf(surplus.endurance_hours)
    assert surplus.time_to_full_hours == pytest.approx(80.0 / 45.0)
    sustaining = estimate_net_energy_balance(100.5, load, batt)
    assert sustaining.mode is EnduranceMode.SUSTAINING
    deficit = estimate_net_energy_balance(60.0, load, batt)
    assert deficit.mode is EnduranceMode.NET_DEFICIT
    assert deficit.endurance_hours == pytest.approx(100.0 / 40.0)
    night = estimate_net_energy_balance(0.0, load, batt)
    assert night.mode is EnduranceMode.NIGHT_DRAIN
    assert night.endurance_hours == pytest.approx(1.0)


def test_mission_energy_forecast_surplus_and_depletion() -> None:
    batt = BatteryPackState(stored_wh=100.0, capacity_wh=250.0, reserve_wh=30.0, charge_efficiency=0.9)
    load = LoadProfile(propulsion_w=70.0, avionics_w=10.0, payload_w=5.0)
    day = SolarIrradiance(900.0, 100.0, 180.0, 75.0)
    night = SolarIrradiance(0.0, 0.0, 270.0, -10.0)
    ok_forecast = forecast_mission_energy(
        [MissionSolarSegment(2.0, day, WingAttitude(), load), MissionSolarSegment(1.0, night, WingAttitude(), load)],
        batt,
    )
    assert ok_forecast.survives_above_reserve
    assert ok_forecast.depletion_hour is None
    assert ok_forecast.total_solar_wh > 0.0
    low_batt = BatteryPackState(stored_wh=60.0, capacity_wh=250.0, reserve_wh=30.0, charge_efficiency=0.9)
    fail_forecast = forecast_mission_energy([MissionSolarSegment(1.0, night, WingAttitude(), load)], low_batt)
    assert not fail_forecast.survives_above_reserve
    assert fail_forecast.depletion_hour == pytest.approx(30.0 / 85.0)
