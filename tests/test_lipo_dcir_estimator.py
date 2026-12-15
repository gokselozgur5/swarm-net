"""Unit tests for swarm_net.lipo_dcir_estimator."""

from dataclasses import replace
import math
import pytest

from swarm_net.lipo_dcir_estimator import (
    DcirHealthState,
    LipoDcirConfig,
    LipoDcirEstimator,
)


def test_rejects_invalid_and_small_steps() -> None:
    est = LipoDcirEstimator()
    assert est.snapshot() is None
    assert est.update(math.nan, 10.0) is None
    assert est.update(0.5, math.inf) is None
    assert est.update(0.1, 1.5) is None
    assert est.snapshot() is None


def test_tracks_ewma_and_classifies_health_fade() -> None:
    cfg = LipoDcirConfig(
        baseline_dcir_ohm=0.020,
        ewma_alpha=0.5,
        min_delta_i_a=2.0,
        degraded_ratio=1.5,
        critical_ratio=2.0,
    )
    est = LipoDcirEstimator(cfg)

    s1 = est.update(-0.20, 10.0)
    assert s1 is not None
    assert s1.dcir_ohm == pytest.approx(0.020)
    assert s1.health == DcirHealthState.NOMINAL

    s2 = est.update(-0.40, 10.0)
    assert s2 is not None
    assert s2.dcir_ohm == pytest.approx(0.030)
    assert s2.health == DcirHealthState.DEGRADED

    s3 = est.update(-0.50, 10.0)
    assert s3 is not None
    assert s3.dcir_ohm == pytest.approx(0.040)
    assert s3.health == DcirHealthState.CRITICAL
    assert s3.sample_count == 3


def test_rejects_non_finite_config() -> None:
    with pytest.raises(ValueError):
        LipoDcirEstimator(LipoDcirConfig(min_delta_i_a=math.nan)).update(0.05, 0.1)
    with pytest.raises(ValueError):
        LipoDcirEstimator(
            LipoDcirConfig(critical_ratio=math.nan, degraded_ratio=math.nan)
        ).update(-0.5, 4.0)
    with pytest.raises(ValueError):
        LipoDcirEstimator(LipoDcirConfig(ewma_alpha=math.nan)).update(-0.1, 4.0)
    with pytest.raises(ValueError):
        LipoDcirEstimator(LipoDcirConfig(baseline_dcir_ohm=math.nan)).update(-0.5, 4.0)
    assert LipoDcirEstimator().update(0.05, 0.1) is None


def test_rejects_negative_ewma_alpha() -> None:
    est = LipoDcirEstimator(LipoDcirConfig())
    assert est.update(0.05, 2.0) is not None
    second = est.update(0.10, 2.0)
    assert second is not None
    assert second.dcir_ohm == 0.03125

    neg = LipoDcirEstimator(replace(LipoDcirConfig(), ewma_alpha=-1.0))
    with pytest.raises(ValueError, match="ewma_alpha must be non-negative"):
        neg.update(0.05, 2.0)
        neg.update(0.10, 2.0)


def test_rejects_ewma_alpha_above_one() -> None:
    est = LipoDcirEstimator(LipoDcirConfig())
    assert est.update(0.05, 2.0) is not None
    second = est.update(0.10, 2.0)
    assert second is not None
    assert second.dcir_ohm == 0.03125

    heavy = LipoDcirEstimator(replace(LipoDcirConfig(), ewma_alpha=2.0))
    with pytest.raises(ValueError, match="ewma_alpha must be at most 1"):
        heavy.update(0.05, 2.0)
        heavy.update(0.10, 2.0)


def test_rejects_non_positive_min_delta_i() -> None:
    assert LipoDcirEstimator().update(0.05, 1.0) is None

    zero = LipoDcirEstimator(replace(LipoDcirConfig(), min_delta_i_a=0.0))
    with pytest.raises(ValueError, match="min_delta_i_a must be positive"):
        zero.update(0.05, 1.0)

    neg = LipoDcirEstimator(replace(LipoDcirConfig(), min_delta_i_a=-1.0))
    with pytest.raises(ValueError, match="min_delta_i_a must be positive"):
        neg.update(0.05, 1.0)


def test_rejects_inverted_health_ratios() -> None:
    snap = LipoDcirEstimator().update(0.085, 2.0)
    assert snap is not None
    assert snap.health == DcirHealthState.DEGRADED

    inverted = LipoDcirEstimator(
        replace(LipoDcirConfig(), degraded_ratio=2.5, critical_ratio=1.5)
    )
    with pytest.raises(ValueError, match="DCIR health ratios must be ordered"):
        inverted.update(0.085, 2.0)


def test_rejects_non_positive_baseline() -> None:
    snap = LipoDcirEstimator().update(0.05, 2.0)
    assert snap is not None
    assert snap.health == DcirHealthState.NOMINAL

    zero = LipoDcirEstimator(replace(LipoDcirConfig(), baseline_dcir_ohm=0.0))
    with pytest.raises(ValueError, match="baseline_dcir_ohm must be positive"):
        zero.update(0.05, 2.0)

    neg = LipoDcirEstimator(replace(LipoDcirConfig(), baseline_dcir_ohm=-1.0))
    with pytest.raises(ValueError, match="baseline_dcir_ohm must be positive"):
        neg.update(0.05, 2.0)


def test_rejects_non_positive_degraded_ratio() -> None:
    snap = LipoDcirEstimator().update(0.05, 2.0)
    assert snap is not None
    assert snap.health == DcirHealthState.NOMINAL

    neg = LipoDcirEstimator(replace(LipoDcirConfig(), degraded_ratio=-1.0))
    with pytest.raises(ValueError, match="degraded_ratio must be positive"):
        neg.update(0.05, 2.0)

    zero = LipoDcirEstimator(replace(LipoDcirConfig(), degraded_ratio=0.0))
    with pytest.raises(ValueError, match="degraded_ratio must be positive"):
        zero.update(0.05, 2.0)


def test_rejects_baseline_below_ratio_floor() -> None:
    snap = LipoDcirEstimator().update(0.05, 2.0)
    assert snap is not None
    assert snap.health == DcirHealthState.NOMINAL

    tiny = LipoDcirEstimator(replace(LipoDcirConfig(), baseline_dcir_ohm=1e-12))
    with pytest.raises(ValueError, match="baseline_dcir_ohm must be at least 1e-9"):
        tiny.update(0.05, 2.0)

    floor = LipoDcirEstimator(replace(LipoDcirConfig(), baseline_dcir_ohm=1e-9))
    allowed = floor.update(0.05, 2.0)
    assert allowed is not None


def test_equal_dcir_stays_exact() -> None:
    cfg = LipoDcirConfig(ewma_alpha=0.3, baseline_dcir_ohm=0.1, min_delta_i_a=2.0)

    est = LipoDcirEstimator(cfg)
    for _ in range(10):
        snap = est.update(0.2, 2.0)
    assert snap is not None
    assert snap.dcir_ohm == 0.1

    est = LipoDcirEstimator(cfg)
    for _ in range(10):
        snap = est.update(1.0, 2.0)
    assert snap is not None
    assert snap.dcir_ohm == 0.5

    est = LipoDcirEstimator(cfg)
    snap = est.update(0.2, 2.0)
    assert snap is not None
    assert snap.dcir_ohm == 0.1

    est = LipoDcirEstimator(cfg)
    est.update(0.2, 2.0)
    snap = est.update(0.4, 2.0)
    assert snap is not None
    assert snap.dcir_ohm == 0.13
