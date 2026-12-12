"""Unit tests for swarm_net.multi_target_jpda."""

import math
import pytest

from swarm_net.multi_target_jpda import JpdaConfig, JpdaTracker, Track, TrackState


def test_rejects_non_finite_inputs() -> None:
    tracker = JpdaTracker()
    with pytest.raises(ValueError):
        tracker.step([[math.nan, 0.0, 0.0]], 0.1)
    with pytest.raises(ValueError):
        tracker.step([[0.0, 0.0, 0.0]], math.inf)


def test_confirms_coasts_and_deletes_track() -> None:
    cfg = JpdaConfig(confirm_hits=2, max_coast_misses=1)
    tracker = JpdaTracker(cfg)
    tracker.step([[1.0, 0.0, 0.0]], 0.1)
    assert tracker.tracks[0].state == TrackState.TENTATIVE
    tracker.step([[1.1, 0.0, 0.0]], 0.1)
    assert tracker.tracks[0].state == TrackState.CONFIRMED
    tracker.step([], 0.1)
    assert tracker.tracks[0].state == TrackState.COASTED
    tracker.step([], 0.1)
    assert tracker.tracks == []


def test_out_of_gate_spawns_new_track() -> None:
    tracker = JpdaTracker()
    tracker.step([[0.0, 0.0, 0.0]], 0.1)
    tracker.step([[100.0, 0.0, 0.0]], 0.1)
    assert len(tracker.tracks) == 2


def test_non_finite_gate_raises_and_finite_gate_associates() -> None:
    seeded = JpdaTracker(JpdaConfig(gate_threshold=float("nan")))
    seeded.tracks.append(Track(id=1, pos=[0.0, 0.0, 0.0], hits=1))
    seeded._next_id = 2
    with pytest.raises(ValueError):
        seeded.step([(0.0, 0.0, 0.0)], 1.0)

    finite = JpdaTracker(JpdaConfig(gate_threshold=9.21))
    finite.tracks.append(Track(id=1, pos=[0.0, 0.0, 0.0], hits=1))
    finite._next_id = 2
    finite.step([(0.0, 0.0, 0.0)], 1.0)
    assert len(finite.tracks) == 1
    assert finite.tracks[0].hits == 2
    assert finite.tracks[0].misses == 0


def test_non_finite_process_noise_raises_and_finite_noise_associates() -> None:
    seeded = JpdaTracker(JpdaConfig(process_noise=float("nan")))
    seeded.tracks.append(Track(id=1, pos=[0.0, 0.0, 0.0], hits=1))
    seeded._next_id = 2
    with pytest.raises(ValueError):
        seeded.step([(0.0, 0.0, 0.0)], 1.0)

    finite = JpdaTracker(JpdaConfig(process_noise=0.5))
    finite.tracks.append(Track(id=1, pos=[0.0, 0.0, 0.0], hits=1))
    finite._next_id = 2
    finite.step([(0.0, 0.0, 0.0)], 1.0)
    assert len(finite.tracks) == 1
    assert finite.tracks[0].hits == 2
    assert finite.tracks[0].cov_diag == [1.0, 1.0, 1.0]


def test_non_finite_confirm_hits_raises_and_finite_hits_confirm() -> None:
    seeded = JpdaTracker(JpdaConfig(confirm_hits=float("nan")))
    seeded.tracks.append(Track(id=1, pos=[0.0, 0.0, 0.0], hits=2))
    seeded._next_id = 2
    with pytest.raises(ValueError):
        seeded.step([(0.0, 0.0, 0.0)], 1.0)

    finite = JpdaTracker(JpdaConfig(confirm_hits=3))
    finite.tracks.append(Track(id=1, pos=[0.0, 0.0, 0.0], hits=2))
    finite._next_id = 2
    finite.step([(0.0, 0.0, 0.0)], 1.0)
    assert len(finite.tracks) == 1
    assert finite.tracks[0].hits == 3
    assert finite.tracks[0].state == TrackState.CONFIRMED


def test_non_finite_max_coast_misses_raises_and_finite_coast_keeps_track() -> None:
    seeded = JpdaTracker(JpdaConfig(max_coast_misses=float("nan")))
    seeded.tracks.append(Track(id=1, pos=[0.0, 0.0, 0.0], hits=1, misses=0))
    with pytest.raises(ValueError):
        seeded.step([], 1.0)

    finite = JpdaTracker(JpdaConfig(max_coast_misses=5))
    finite.tracks.append(Track(id=1, pos=[0.0, 0.0, 0.0], hits=1, misses=0))
    finite.step([], 1.0)
    assert len(finite.tracks) == 1
    assert finite.tracks[0].misses == 1


def test_mahalanobis_sq_rejects_covariance_below_floor() -> None:
    track = Track(1, [0, 0, 0], cov_diag=[1, 1, 1])
    assert JpdaTracker.mahalanobis_sq(track, (1, 0, 0)) == 1.0
    for cov_x in (1e-12, 0.0, -1.0):
        low = Track(1, [0, 0, 0], cov_diag=[cov_x, 1.0, 1.0])
        with pytest.raises(ValueError, match="cov_diag must be at least 1e-6"):
            JpdaTracker.mahalanobis_sq(low, (1.0, 0.0, 0.0))
    floor = Track(1, [0, 0, 0], cov_diag=[1e-6, 1.0, 1.0])
    assert JpdaTracker.mahalanobis_sq(floor, (1.0, 0.0, 0.0)) == 1000000.0
