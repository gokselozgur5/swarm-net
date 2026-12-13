"""Unit tests for swarm_net.ewma_variance_track."""

import math
import pytest

from swarm_net.ewma_variance_track import EwmaConfig, EwmaReading, EwmaVarianceTracker


def test_rejects_invalid_config_and_non_finite_samples() -> None:
    for bad_alpha in (0.0, -0.1, 1.1, math.nan, math.inf):
        with pytest.raises(ValueError):
            EwmaVarianceTracker(EwmaConfig(alpha=bad_alpha, z_threshold=3.0))
    for bad_thresh in (0.0, -1.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            EwmaVarianceTracker(EwmaConfig(alpha=0.2, z_threshold=bad_thresh))
    tracker = EwmaVarianceTracker(EwmaConfig(alpha=0.2, z_threshold=3.0))
    for bad_sample in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError):
            tracker.update(bad_sample)


def test_tracks_mean_variance_anomaly_and_reset() -> None:
    tracker = EwmaVarianceTracker(EwmaConfig(alpha=0.2, z_threshold=2.0))
    for _ in range(20):
        reading = tracker.update(10.0)
        assert not reading.is_anomaly
    spike = tracker.update(50.0)
    assert spike.is_anomaly and spike.z_score >= 2.0 and tracker.count == 21
    tracker.reset()
    assert tracker.count == 0
    after_reset = tracker.update(5.0)
    assert after_reset.mean == 5.0 and after_reset.variance == 0.0


def test_reject_ewma_standard_deviation_at_or_below_floor() -> None:
    cfg = EwmaConfig(0.5, 3.0)

    tracker = EwmaVarianceTracker(cfg)
    tracker.update(0.0)
    reading = tracker.update(0.0)
    assert reading == EwmaReading(0.0, 0.0, 0.0, 0.0, False, 2)

    tracker = EwmaVarianceTracker(cfg)
    tracker.update(0.0)
    with pytest.raises(ValueError, match="standard deviation must exceed 1e-12"):
        tracker.update(2e-12)

    tracker = EwmaVarianceTracker(cfg)
    tracker.update(0.0)
    reading = tracker.update(2.000002e-12)
    assert reading == EwmaReading(1.000001e-12, 1.000002000001e-24, 1.000001e-12, 1.0, False, 2)

    tracker = EwmaVarianceTracker(cfg)
    tracker.update(0.0)
    reading = tracker.update(2e-11)
    assert reading == EwmaReading(1e-11, 9.999999999999999e-23, 1e-11, 1.0, False, 2)
