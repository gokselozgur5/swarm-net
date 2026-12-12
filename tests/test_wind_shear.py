"""Unit tests for 3D wind shear and gust alert estimation."""

import math
import pytest

from swarm_net.wind_shear import (
    ShearAlertLevel,
    ShearThresholds,
    WindSample3D,
    assess_wind_shear,
    classify_wind_shear,
    compute_horizontal_gust_delta,
    compute_vertical_shear,
)


def test_empty_and_single_sample_return_none() -> None:
    assert assess_wind_shear([]).alert_level is ShearAlertLevel.NONE
    one = [WindSample3D(3.0, 4.0, 0.0, 100.0, 1.0)]
    report = assess_wind_shear(one)
    assert report.vertical_shear_s == 0.0
    assert report.gust_delta_mps == 0.0
    assert report.alert_level is ShearAlertLevel.NONE


def test_vertical_shear_and_extreme_alert() -> None:
    samples = [
        WindSample3D(0.0, 0.0, 0.0, 100.0, 0.0),
        WindSample3D(10.0, 0.0, 0.0, 150.0, 1.0),
    ]
    assert compute_vertical_shear(samples) == 0.2
    assert assess_wind_shear(samples).alert_level is ShearAlertLevel.EXTREME


def test_horizontal_gust_triggers_moderate_and_severe() -> None:
    mod_samples = [
        WindSample3D(2.0, 0.0, 0.0, 100.0, 0.0),
        WindSample3D(8.5, 0.0, 0.0, 100.0, 1.0),
    ]
    assert compute_horizontal_gust_delta(mod_samples) == 6.5
    assert assess_wind_shear(mod_samples).alert_level is ShearAlertLevel.MODERATE

    sev_samples = [
        WindSample3D(1.0, 0.0, 0.0, 100.0, 0.0),
        WindSample3D(11.0, 0.0, 0.0, 100.0, 1.0),
    ]
    assert assess_wind_shear(sev_samples).alert_level is ShearAlertLevel.SEVERE


def test_level_flight_altitude_jitter_does_not_raise_alert() -> None:
    jitter_pair = [
        WindSample3D(5.0, 0.0, 0.0, 100.00, 0.0),
        WindSample3D(5.3, 0.0, 0.0, 100.01, 0.1),
    ]
    report = assess_wind_shear(jitter_pair)
    assert report.vertical_shear_s == 0.0
    assert report.alert_level is ShearAlertLevel.NONE

    level_series = [
        WindSample3D(5.0 + (0.1 if i % 2 else -0.1), 0.0, 0.0, 100.0 + (i - 5) * 0.01, i * 0.1)
        for i in range(10)
    ]
    series_report = assess_wind_shear(level_series)
    assert series_report.vertical_shear_s == 0.0
    assert series_report.alert_level is ShearAlertLevel.NONE

    gust_with_jitter = [
        WindSample3D(2.0, 0.0, 0.0, 100.00, 0.0),
        WindSample3D(8.5, 0.0, 0.0, 100.01, 1.0),
    ]
    assert assess_wind_shear(gust_with_jitter).alert_level is ShearAlertLevel.MODERATE


def test_compute_vertical_shear_rejects_non_positive_min_altitude_delta() -> None:
    samples = [
        WindSample3D(0.0, 0.0, 0.0, 100.0, 0.0),
        WindSample3D(5.0, 0.0, 0.0, 100.0, 1.0),
    ]
    with pytest.raises(ValueError):
        compute_vertical_shear(samples, min_altitude_delta_m=0.0)
    with pytest.raises(ValueError):
        compute_vertical_shear(samples, min_altitude_delta_m=-1.0)
    with pytest.raises(ValueError):
        compute_vertical_shear(samples, min_altitude_delta_m=math.nan)


def test_nan_samples_and_metrics_raise_value_error() -> None:
    nan_samples = [
        WindSample3D(math.nan, 0.0, 0.0, 100.0, 0.0),
        WindSample3D(5.0, 0.0, 0.0, 150.0, 1.0),
    ]
    with pytest.raises(ValueError):
        compute_vertical_shear(nan_samples)
    with pytest.raises(ValueError):
        classify_wind_shear(math.nan, 0.0)
    with pytest.raises(ValueError):
        classify_wind_shear(0.0, math.nan)


def test_classify_rejects_non_finite_extreme_shear_threshold() -> None:
    assert classify_wind_shear(1.0, 0.0) is ShearAlertLevel.EXTREME
    assert classify_wind_shear(0.0, 0.0) is ShearAlertLevel.NONE
    with pytest.raises(ValueError):
        classify_wind_shear(
            1.0,
            0.0,
            ShearThresholds(extreme_shear_s=float("nan")),
        )


def test_classify_rejects_non_finite_severe_shear_threshold() -> None:
    assert classify_wind_shear(0.12, 0.0) is ShearAlertLevel.SEVERE
    assert classify_wind_shear(1.0, 0.0) is ShearAlertLevel.EXTREME
    assert classify_wind_shear(0.0, 0.0) is ShearAlertLevel.NONE
    with pytest.raises(ValueError):
        classify_wind_shear(
            0.12,
            0.0,
            ShearThresholds(severe_shear_s=float("nan")),
        )


def test_classify_rejects_non_finite_moderate_shear_threshold() -> None:
    assert classify_wind_shear(0.06, 0.0) is ShearAlertLevel.MODERATE
    assert classify_wind_shear(0.12, 0.0) is ShearAlertLevel.SEVERE
    assert classify_wind_shear(0.0, 0.0) is ShearAlertLevel.NONE
    with pytest.raises(ValueError):
        classify_wind_shear(
            0.06,
            0.0,
            ShearThresholds(moderate_shear_s=float("nan")),
        )


def test_classify_rejects_non_finite_gust_delta_threshold() -> None:
    assert classify_wind_shear(0.0, 7.0) is ShearAlertLevel.MODERATE
    assert classify_wind_shear(0.06, 0.0) is ShearAlertLevel.MODERATE
    assert classify_wind_shear(0.0, 0.0) is ShearAlertLevel.NONE
    with pytest.raises(ValueError):
        classify_wind_shear(
            0.0,
            7.0,
            ShearThresholds(gust_delta_mps=float("nan")),
        )
