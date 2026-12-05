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
