"""Unit tests for swarm_net.ewma_variance_track."""

import math
import pytest

from swarm_net.ewma_variance_track import EwmaConfig, EwmaVarianceTracker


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
