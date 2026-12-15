"""Unit tests for LiPo thermal runaway early warning and emergency land guard."""

import math

import pytest

from swarm_net.thermal_runaway import (
    LandGuardAction,
    RunawaySeverity,
    ThermalRunawayConfig,
    ThermalRunawayGuard,
    ThermalSample,
    ThermalSlopeEstimate,
    analyze_cell_imbalance,
    classify_runaway_risk,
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


def test_analyze_cell_imbalance_reports_equal_cell_voltage() -> None:
    assert analyze_cell_imbalance([0.1] * 10).mean_cell_v == 0.1
    assert analyze_cell_imbalance([3.7] * 10).mean_cell_v == 3.7
    assert analyze_cell_imbalance([0.1]).mean_cell_v == 0.1
    assert analyze_cell_imbalance([0.1, 0.2]).mean_cell_v == 0.15000000000000002


def test_thermal_slope_and_eta_estimation() -> None:
    cfg = ThermalRunawayConfig(warn_slope_c_per_s=0.25, critical_slope_c_per_s=0.60, ema_alpha=0.5)
    s1 = compute_thermal_slope(30.0, 32.0, dt_s=2.0, prev_ema_slope=None, cfg=cfg)
    assert s1.slope_c_per_s == pytest.approx(1.0)
    assert s1.slope_critical is True
    s2 = compute_thermal_slope(32.0, 32.4, dt_s=2.0, prev_ema_slope=s1.ema_slope_c_per_s, cfg=cfg)
    assert s2.ema_slope_c_per_s == pytest.approx(0.6)
    assert estimate_time_to_runaway_s(65.0, 0.5, 85.0) == pytest.approx(40.0)
    assert estimate_time_to_runaway_s(65.0, -0.1, 85.0) is None


def test_guard_composite_early_warning_and_nominal() -> None:
    cfg = ThermalRunawayConfig(ema_alpha=1.0, warn_slope_c_per_s=0.3, imbalance_warn_v=0.12)
    guard = ThermalRunawayGuard(cfg)
    nom = guard.evaluate(ThermalSample(0.0, 32.0, (3.90, 3.91, 3.90, 3.89)))
    assert nom.severity == RunawaySeverity.NOMINAL
    assert nom.action == LandGuardAction.CONTINUE
    adv = guard.evaluate(ThermalSample(1.0, 32.4, (3.90, 3.91, 3.90, 3.89)))
    assert adv.severity == RunawaySeverity.ADVISORY
    assert adv.action == LandGuardAction.REDUCE_LOAD
    warn = guard.evaluate(ThermalSample(2.0, 32.8, (3.90, 3.74, 3.89, 3.88)))
    assert warn.severity == RunawaySeverity.WARNING
    assert warn.action == LandGuardAction.RETURN_TO_HOME
    assert "warn_slope" in warn.reasons and "cell_imbalance_warn" in warn.reasons


def test_guard_latches_emergency_land_and_resets() -> None:
    cfg = ThermalRunawayConfig(ema_alpha=1.0, critical_temp_c=70.0, runaway_temp_c=85.0, critical_slope_c_per_s=0.6, latch_confirm_steps=2)
    guard = ThermalRunawayGuard(cfg)
    guard.evaluate(ThermalSample(0.0, 70.0, (3.70, 3.68, 3.71, 3.69)))
    first = guard.evaluate(ThermalSample(1.0, 71.0, (3.70, 3.68, 3.71, 3.69)))
    assert first.severity == RunawaySeverity.WARNING
    assert first.emergency_land_latched is False
    second = guard.evaluate(ThermalSample(2.0, 72.0, (3.70, 3.68, 3.71, 3.69)))
    assert second.severity == RunawaySeverity.EMERGENCY_LAND
    assert second.action == LandGuardAction.EMERGENCY_LAND
    assert second.emergency_land_latched is True
    cooled = guard.evaluate(ThermalSample(10.0, 35.0, (3.95, 3.95, 3.95, 3.95)))
    assert cooled.severity == RunawaySeverity.EMERGENCY_LAND
    guard.reset()
    recovered = guard.evaluate(ThermalSample(11.0, 35.0, (3.95, 3.95, 3.95, 3.95)))
    assert recovered.severity == RunawaySeverity.NOMINAL


def test_guard_immediate_runaway_and_non_monotonic_time() -> None:
    guard = ThermalRunawayGuard(ThermalRunawayConfig(runaway_temp_c=85.0, latch_confirm_steps=3))
    out = guard.evaluate(ThermalSample(5.0, 86.0, (3.60, 3.61, 3.59, 3.60)))
    assert out.severity == RunawaySeverity.EMERGENCY_LAND
    assert out.time_to_runaway_s == 0.0
    with pytest.raises(ValueError):
        guard.evaluate(ThermalSample(5.0, 80.0, (3.60, 3.61, 3.59, 3.60)))


def _quiet_slope() -> ThermalSlopeEstimate:
    return ThermalSlopeEstimate(1.0, 0.0, 0.0, 0.0, False, False)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_classify_rejects_missing_pack_temperature(bad: float) -> None:
    imbalance = analyze_cell_imbalance((3.90, 3.91, 3.90, 3.89))
    with pytest.raises(ValueError, match="pack_temp_c"):
        classify_runaway_risk(bad, _quiet_slope(), imbalance)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_slope_rejects_missing_previous_filter(bad: float) -> None:
    with pytest.raises(ValueError, match="prev_ema_slope"):
        compute_thermal_slope(30.0, 30.0, 1.0, prev_ema_slope=bad)


def test_flat_trend_without_previous_slope_stays_finite() -> None:
    slope = compute_thermal_slope(30.0, 30.0, 1.0, prev_ema_slope=None)
    assert slope.slope_c_per_s == pytest.approx(0.0)
    assert slope.slope_warn is False and slope.slope_critical is False
    assert estimate_time_to_runaway_s(30.0, slope.ema_slope_c_per_s, 85.0) is None


@pytest.mark.parametrize("field", ["temp_c", "slope_c_per_s", "runaway_temp_c"])
@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_time_estimator_rejects_missing_input(field: str, bad: float) -> None:
    values = {"temp_c": 40.0, "slope_c_per_s": 0.2, "runaway_temp_c": 85.0}
    values[field] = bad
    with pytest.raises(ValueError, match=field):
        estimate_time_to_runaway_s(**values)


@pytest.mark.parametrize("rate_hz", [10.0, 100.0])
def test_guard_ignores_quantized_step_at_high_telemetry_rates(rate_hz: float) -> None:
    guard = ThermalRunawayGuard()
    dt = 1.0 / rate_hz
    healthy = (3.90, 3.90, 3.90, 3.90)
    guard.evaluate(ThermalSample(0.0, 40.0, healthy))
    for step in range(1, int(rate_hz * 2) + 1):
        out = guard.evaluate(ThermalSample(step * dt, 40.1, healthy))
        assert out.action == LandGuardAction.CONTINUE
        assert "warn_slope" not in out.reasons and "critical_slope" not in out.reasons


def test_guard_ignores_quantization_jitter_and_does_not_false_latch() -> None:
    healthy = (3.90, 3.90, 3.90, 3.90)
    guard = ThermalRunawayGuard()
    for step in range(50):
        temp = 40.0 if step % 2 == 0 else 40.1
        out = guard.evaluate(ThermalSample(step * 0.1, temp, healthy))
        assert out.action == LandGuardAction.CONTINUE
    low_cells = (3.05, 3.05, 3.05, 3.05)
    guard.reset()
    guard.evaluate(ThermalSample(0.0, 40.0, low_cells))
    for step in range(1, 25):
        out = guard.evaluate(ThermalSample(step * 0.1, 40.1, low_cells))
        assert out.emergency_land_latched is False


def test_estimate_time_to_runaway_rejects_subthreshold_positive_slope() -> None:
    assert estimate_time_to_runaway_s(20.0, 0.0, 60.0) is None
    assert estimate_time_to_runaway_s(20.0, -0.1, 60.0) is None
    assert estimate_time_to_runaway_s(20.0, 1e-5, 60.0) == pytest.approx(3999999.9999999995)
    assert estimate_time_to_runaway_s(20.0, 1.000001e-6, 60.0) == pytest.approx(39999960.00004)
    with pytest.raises(ValueError, match="slope_c_per_s must exceed 1e-6"):
        estimate_time_to_runaway_s(20.0, 1e-6, 60.0)


def test_equal_slope_stays_exact() -> None:
    cfg = ThermalRunawayConfig(ema_alpha=0.3)
    prev: float | None = None
    prev_temp = 0.0
    for _ in range(10):
        report = compute_thermal_slope(prev_temp, 0.1, dt_s=1.0, prev_ema_slope=prev, cfg=cfg)
        prev = report.ema_slope_c_per_s
    assert report.ema_slope_c_per_s == 0.1
    prev = None
    for _ in range(10):
        report = compute_thermal_slope(prev_temp, 0.5, dt_s=1.0, prev_ema_slope=prev, cfg=cfg)
        prev = report.ema_slope_c_per_s
    assert report.ema_slope_c_per_s == 0.5
    report = compute_thermal_slope(prev_temp, 0.1, dt_s=1.0, cfg=cfg)
    assert report.ema_slope_c_per_s == 0.1
    r1 = compute_thermal_slope(prev_temp, 0.1, dt_s=1.0, cfg=cfg)
    r2 = compute_thermal_slope(prev_temp, 0.2, dt_s=1.0, prev_ema_slope=r1.ema_slope_c_per_s, cfg=cfg)
    assert r2.ema_slope_c_per_s == 0.13
