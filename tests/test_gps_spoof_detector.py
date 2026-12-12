"""Unit tests for GPS spoofing and clock-drift anomaly detector."""
import math

import pytest

from swarm_net.gps_spoof_detector import GpsSample, GpsSpoofDetector, SpoofConfig, SpoofStatus


def _nominal(**overrides) -> GpsSample:
    base = dict(
        pos_innovation_m=(0.5, -0.4, 0.3),
        pos_std_m=1.5,
        gps_vel_mps=(10.0, 0.0, 0.0),
        ins_vel_mps=(10.2, -0.1, 0.0),
        clock_offset_s=0.001,
        dt_s=1.0,
    )
    base.update(overrides)
    return GpsSample(**base)


def test_nominal_and_anomalies() -> None:
    det = GpsSpoofDetector(SpoofConfig())
    assert det.evaluate(_nominal()) == SpoofStatus.NOMINAL
    assert det.evaluate(_nominal(pos_innovation_m=(10.0, 0.0, 0.0))) == SpoofStatus.CHI_SQUARED_ANOMALY
    assert det.evaluate(_nominal(gps_vel_mps=(35.0, 0.0, 0.0))) == SpoofStatus.VELOCITY_MISMATCH
    assert det.evaluate(_nominal(clock_offset_s=0.02)) == SpoofStatus.CLOCK_DRIFT_ANOMALY


def test_nan_chi2_threshold_raises_and_finite_cases_hold() -> None:
    anomaly = GpsSample((10.0, 0.0, 0.0), 1.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 1.0)
    nominal = GpsSample((0.0, 0.0, 0.0), 1.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 1.0)
    assert GpsSpoofDetector().evaluate(anomaly) == SpoofStatus.CHI_SQUARED_ANOMALY
    assert GpsSpoofDetector().evaluate(nominal) == SpoofStatus.NOMINAL
    with pytest.raises(ValueError):
        GpsSpoofDetector(SpoofConfig(chi2_threshold=float("nan"))).evaluate(anomaly)


def test_nan_max_velocity_delta_raises_and_finite_cases_hold() -> None:
    mismatch = GpsSample((0.0, 0.0, 0.0), 1.0, (20.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 1.0)
    nominal = GpsSample((0.0, 0.0, 0.0), 1.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 1.0)
    assert GpsSpoofDetector().evaluate(mismatch) == SpoofStatus.VELOCITY_MISMATCH
    assert GpsSpoofDetector().evaluate(nominal) == SpoofStatus.NOMINAL
    with pytest.raises(ValueError):
        GpsSpoofDetector(SpoofConfig(max_velocity_delta_mps=float("nan"))).evaluate(mismatch)


def test_non_finite_guards() -> None:
    det = GpsSpoofDetector()
    assert det.evaluate(_nominal(pos_std_m=math.nan)) == SpoofStatus.INVALID_INPUT
    assert det.evaluate(_nominal(dt_s=0.0)) == SpoofStatus.INVALID_INPUT
    assert det.evaluate(_nominal(clock_offset_s=math.inf)) == SpoofStatus.INVALID_INPUT
