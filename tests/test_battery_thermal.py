"""Unit tests for battery thermal runaway and derating model."""

from dataclasses import replace

import pytest

from swarm_net.battery_thermal import (
    ThermalAlert,
    ThermalState,
    ThermalThresholds,
    classify_thermal_alert,
    compute_derating_factor,
    step_thermal_state,
)


def test_step_thermal_state_heats_and_cools() -> None:
    heated = step_thermal_state(ThermalState(temp_c=25.0), power_loss_w=90.0, dt_s=10.0)
    assert heated.temp_c == pytest.approx(26.0)
    cooled = step_thermal_state(ThermalState(temp_c=40.0), power_loss_w=0.0, dt_s=9.0)
    assert cooled.temp_c < 40.0


def test_step_thermal_state_rejects_non_positive_dt() -> None:
    with pytest.raises(ValueError):
        step_thermal_state(ThermalState(temp_c=25.0), power_loss_w=10.0, dt_s=0.0)


def test_step_thermal_state_rejects_negative_power_loss() -> None:
    state = ThermalState(temp_c=25.0)
    heated = step_thermal_state(state, power_loss_w=10.0, dt_s=1.0)
    assert heated.temp_c == 25.011111111111113
    with pytest.raises(ValueError, match="power_loss_w must be non-negative"):
        step_thermal_state(state, power_loss_w=-10.0, dt_s=1.0)


def test_compute_derating_factor_piecewise_linear() -> None:
    th = ThermalThresholds()
    assert compute_derating_factor(30.0, th) == pytest.approx(1.0)
    assert compute_derating_factor(52.5, th) == pytest.approx(0.6)
    assert compute_derating_factor(70.0, th) == pytest.approx(0.2)


def test_compute_derating_factor_rejects_non_finite_derate_end_c() -> None:
    assert compute_derating_factor(70.0) == pytest.approx(0.2)
    assert compute_derating_factor(25.0) == pytest.approx(1.0)
    assert compute_derating_factor(52.5) == pytest.approx(0.6)
    with pytest.raises(ValueError):
        compute_derating_factor(70.0, ThermalThresholds(derate_end_c=float("nan")))


def test_compute_derating_factor_rejects_non_finite_min_derate_factor() -> None:
    assert compute_derating_factor(70.0) == pytest.approx(0.2)
    assert compute_derating_factor(25.0) == pytest.approx(1.0)
    assert compute_derating_factor(52.5) == pytest.approx(0.6)
    with pytest.raises(ValueError):
        compute_derating_factor(70.0, ThermalThresholds(min_derate_factor=float("nan")))


def test_compute_derating_factor_rejects_non_finite_derate_start_c() -> None:
    assert compute_derating_factor(70.0) == pytest.approx(0.2)
    assert compute_derating_factor(25.0) == pytest.approx(1.0)
    assert compute_derating_factor(52.5) == pytest.approx(0.6)
    with pytest.raises(ValueError):
        compute_derating_factor(25.0, ThermalThresholds(derate_start_c=float("nan")))


def test_classify_thermal_alert_regimes() -> None:
    th = ThermalThresholds()
    assert classify_thermal_alert(35.0, th) == ThermalAlert.NOMINAL
    assert classify_thermal_alert(50.0, th) == ThermalAlert.DERATED
    assert classify_thermal_alert(68.0, th) == ThermalAlert.CRITICAL
    assert classify_thermal_alert(85.0, th) == ThermalAlert.RUNAWAY


def test_classify_thermal_alert_rejects_non_finite_runaway_c() -> None:
    assert classify_thermal_alert(90.0) == ThermalAlert.RUNAWAY
    assert classify_thermal_alert(25.0) == ThermalAlert.NOMINAL
    with pytest.raises(ValueError):
        classify_thermal_alert(90.0, ThermalThresholds(runaway_c=float("nan")))


def test_classify_thermal_alert_rejects_non_finite_critical_c() -> None:
    assert classify_thermal_alert(70.0) == ThermalAlert.CRITICAL
    assert classify_thermal_alert(90.0) == ThermalAlert.RUNAWAY
    assert classify_thermal_alert(25.0) == ThermalAlert.NOMINAL
    with pytest.raises(ValueError):
        classify_thermal_alert(70.0, ThermalThresholds(critical_c=float("nan")))


def test_classify_thermal_alert_rejects_inverted_alert_order() -> None:
    assert classify_thermal_alert(70.0) == ThermalAlert.CRITICAL
    inverted = replace(
        ThermalThresholds(),
        critical_c=90.0,
        runaway_c=60.0,
    )
    with pytest.raises(ValueError, match="thermal alert thresholds must be ordered"):
        classify_thermal_alert(70.0, inverted)


def test_classify_thermal_alert_rejects_critical_below_derate_start() -> None:
    assert classify_thermal_alert(50.0) == ThermalAlert.DERATED
    below = replace(ThermalThresholds(), critical_c=40.0)
    with pytest.raises(ValueError, match="thermal alert thresholds must be ordered"):
        classify_thermal_alert(50.0, below)


def test_classify_thermal_alert_rejects_non_finite_derate_start_c() -> None:
    assert classify_thermal_alert(50.0) == ThermalAlert.DERATED
    assert classify_thermal_alert(70.0) == ThermalAlert.CRITICAL
    assert classify_thermal_alert(25.0) == ThermalAlert.NOMINAL
    with pytest.raises(ValueError):
        classify_thermal_alert(50.0, ThermalThresholds(derate_start_c=float("nan")))


@pytest.mark.parametrize("temp_c", [float("nan")])
def test_classify_thermal_alert_missing_reading(temp_c: float) -> None:
    th = ThermalThresholds()
    assert classify_thermal_alert(35.0, th) == ThermalAlert.NOMINAL
    with pytest.raises(ValueError):
        classify_thermal_alert(temp_c, th)


@pytest.mark.parametrize("temp_c", [float("nan"), float("-inf"), float("inf")])
def test_invalid_temperature_allows_no_power(temp_c: float) -> None:
    assert compute_derating_factor(temp_c) == 0.0


@pytest.mark.parametrize(
    "kwargs",
    [
        {"power_loss_w": float("nan"), "dt_s": 1.0},
        {"power_loss_w": 10.0, "dt_s": float("nan")},
        {"power_loss_w": 10.0, "dt_s": float("inf")},
    ],
)
def test_step_thermal_state_rejects_non_finite_inputs(kwargs):
    state = ThermalState(temp_c=30.0)
    with pytest.raises(ValueError, match="finite"):
        step_thermal_state(state, **kwargs)


def test_compute_derating_factor_rejects_negative_min_derate_factor() -> None:
    assert compute_derating_factor(70.0) == 0.2
    zero_floor = replace(ThermalThresholds(), min_derate_factor=0.0)
    assert compute_derating_factor(70.0, zero_floor) == 0.0
    negative_floor = replace(ThermalThresholds(), min_derate_factor=-1.0)
    with pytest.raises(ValueError, match="min_derate_factor must be non-negative"):
        compute_derating_factor(70.0, negative_floor)


def test_compute_derating_factor_rejects_min_derate_factor_above_one() -> None:
    assert compute_derating_factor(50.0) == 0.7333333333333334
    at_one = replace(ThermalThresholds(), min_derate_factor=1.0)
    assert compute_derating_factor(70.0, at_one) == 1.0
    above = replace(ThermalThresholds(), min_derate_factor=2.0)
    with pytest.raises(ValueError, match="min_derate_factor must be at most 1"):
        compute_derating_factor(50.0, above)


def test_compute_derating_factor_rejects_inverted_derate_band() -> None:
    assert compute_derating_factor(50.0) == 0.7333333333333334
    inverted = replace(
        ThermalThresholds(),
        derate_start_c=60.0,
        derate_end_c=45.0,
    )
    with pytest.raises(ValueError, match="derate band must be ordered"):
        compute_derating_factor(50.0, inverted)
