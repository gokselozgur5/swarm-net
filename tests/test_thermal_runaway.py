"""Unit tests for LiPo thermal runaway early warning and emergency land guard."""

import pytest

from swarm_net.thermal_runaway import (
    LandGuardAction,
    RunawaySeverity,
    ThermalRunawayConfig,
    ThermalRunawayGuard,
    ThermalSample,
    analyze_cell_imbalance,
    compute_thermal_slope,
    estimate_time_to_runaway_s,
    validate_thermal_runaway_config,
)


def test_config_validation_rejects_invalid_thresholds() -> None:
    validate_thermal_runaway_config(ThermalRunawayConfig())
    with pytest.raises(ValueError):
        validate_thermal_runaway_config(ThermalRunawayConfig(warn_temp_c=75.0, critical_temp_c=70.0))
    with pytest.raises(ValueError):
        validate_thermal_runaway_config(ThermalRunawayConfig(warn_slope_c_per_s=0.0))
    with pytest.raises(ValueError):
        validate_thermal_runaway_config(ThermalRunawayConfig(ema_alpha=1.5))


def test_cell_imbalance_detects_weakest_cell_and_under_voltage() -> None:
    cfg = ThermalRunawayConfig(imbalance_warn_v=0.10, imbalance_critical_v=0.25, min_cell_critical_v=3.15)
    report = analyze_cell_imbalance((3.85, 3.60, 3.82, 3.84), cfg)
    assert report.weakest_cell_index == 1
    assert report.delta_v == pytest.approx(0.25)
    assert report.imbalance_warn is True
    assert report.imbalance_critical is True
    assert report.under_voltage is False
    low = analyze_cell_imbalance((3.40, 3.10, 3.38), cfg)
    assert low.under_voltage is True
    with pytest.raises(ValueError):
        analyze_cell_imbalance((), cfg)


def test_thermal_slope_and_eta_estimation() -> None:
    cfg = ThermalRunawayConfig(warn_slope_c_per_s=0.25, critical_slope_c_per_s=0.60, ema_alpha=0.5)
    s1 = compute_thermal_slope(30.0, 32.0, dt_s=2.0, prev_ema_slope=None, cfg=cfg)
    assert s1.slope_c_per_s == pytest.approx(1.0)
    assert s1.slope_critical is True
    s2 = compute_thermal_slope(32.0, 32.4, dt_s=2.0, prev_ema_slope=s1.ema_slope_c_per_s, cfg=cfg)
    assert s2.ema_slope_c_per_s == pytest.approx(0.6)
    assert estimate_time_to_runaway_s(65.0, 0.5, 85.0) == pytest.approx(40.0)
    assert estimate_time_to_runaway_s(65.0, -0.1, 85.0) is None
