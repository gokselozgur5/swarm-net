"""Unit tests for swarm_net.solar_endurance_planner."""

import math
import pytest

from swarm_net.solar_endurance_planner import (
    SolarEnduranceConfig,
    evaluate_diurnal_balance,
    max_sustainable_cruise_power_w,
    validate_config,
)


def _sample_cfg() -> SolarEnduranceConfig:
    return SolarEnduranceConfig(
        wing_area_m2=2.5,
        panel_efficiency=0.22,
        mppt_efficiency=0.95,
        cruise_power_w=110.0,
        avionics_power_w=15.0,
        battery_capacity_wh=2000.0,
        reserve_fraction=0.15,
        daylight_hours=12.0,
    )


def test_sustainable_diurnal_balance() -> None:
    report = evaluate_diurnal_balance(_sample_cfg(), 650.0, 0.5)
    assert report.harvested_wh > report.day_load_wh
    assert report.overnight_sustainable is True
    assert report.dawn_margin_wh > 0.0


def test_unsustainable_low_irradiance() -> None:
    report = evaluate_diurnal_balance(_sample_cfg(), 100.0, 0.2)
    assert report.overnight_sustainable is False
    assert report.dawn_margin_wh < 0.0


def test_rejects_non_finite_and_negative_inputs() -> None:
    bad_cfg = SolarEnduranceConfig(
        wing_area_m2=math.nan, panel_efficiency=0.22, mppt_efficiency=0.95,
        cruise_power_w=110.0, avionics_power_w=15.0, battery_capacity_wh=2000.0,
        reserve_fraction=0.15, daylight_hours=12.0,
    )
    with pytest.raises(ValueError):
        validate_config(bad_cfg)
    with pytest.raises(ValueError):
        evaluate_diurnal_balance(_sample_cfg(), -10.0, 0.5)


def test_max_sustainable_cruise_power() -> None:
    max_p = max_sustainable_cruise_power_w(_sample_cfg(), 600.0)
    assert max_p == pytest.approx(141.75)
