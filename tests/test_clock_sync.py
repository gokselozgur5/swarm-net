"""Unit tests for swarm NTP/PTP clock offset, outlier rejection, drift, and epoch conversion."""

import math
import pytest

from swarm_net.clock_sync import (
    ClockFilterConfig,
    ClockSample,
    SkewEstimate,
    SwarmClock,
    SyncExchange,
    compute_offset_s,
    compute_rtt_s,
    estimate_skew_drift,
    exchange_to_sample,
    local_to_swarm,
    offset_at,
    reject_outliers,
    swarm_to_local,
    validate_exchange,
    validate_filter_config,
)


def test_validation_rejects_invalid_exchanges_and_configs() -> None:
    validate_exchange(SyncExchange(t1=10.0, t2=20.0, t3=21.0, t4=12.0))
    for bad_ex in (
        SyncExchange(t1=math.nan, t2=1.0, t3=2.0, t4=3.0),
        SyncExchange(t1=10.0, t2=12.0, t3=13.0, t4=9.0),
        SyncExchange(t1=10.0, t2=15.0, t3=14.0, t4=12.0),
        SyncExchange(t1=10.0, t2=10.0, t3=15.0, t4=12.0),
    ):
        with pytest.raises(ValueError):
            validate_exchange(bad_ex)
    for bad_cfg in (
        ClockFilterConfig(max_rtt_s=-0.01),
        ClockFilterConfig(mad_sigma=0.0),
        ClockFilterConfig(max_history=0),
        ClockFilterConfig(min_samples_for_drift=1),
    ):
        with pytest.raises(ValueError):
            validate_filter_config(bad_cfg)


def test_four_timestamp_rtt_and_offset() -> None:
    ex = SyncExchange(t1=100.0, t2=110.5, t3=111.5, t4=102.0, peer_id="leader-1")
    assert math.isclose(compute_rtt_s(ex), 1.0, rel_tol=1e-12)
    assert math.isclose(compute_offset_s(ex), 10.0, rel_tol=1e-12)
    sample = exchange_to_sample(ex)
    assert sample.peer_id == "leader-1"
    assert math.isclose(sample.t_local, 101.0, rel_tol=1e-12)
    assert math.isclose(sample.offset_s, 10.0, rel_tol=1e-12)
    assert math.isclose(sample.rtt_s, 1.0, rel_tol=1e-12)


def test_outlier_rejection_rtt_gate_and_mad() -> None:
    samples = [
        ClockSample(t_local=0.0, offset_s=5.001, rtt_s=0.02),
        ClockSample(t_local=10.0, offset_s=4.999, rtt_s=0.02),
        ClockSample(t_local=20.0, offset_s=5.000, rtt_s=0.02),
        ClockSample(t_local=30.0, offset_s=5.002, rtt_s=0.02),
        ClockSample(t_local=40.0, offset_s=5.000, rtt_s=0.85),
        ClockSample(t_local=50.0, offset_s=12.500, rtt_s=0.03),
    ]
    inliers, rejected = reject_outliers(samples, max_rtt_s=0.1, mad_sigma=3.5)
    assert len(inliers) == 4
    assert [s.t_local for s in rejected] == [40.0, 50.0]
    exact = [ClockSample(t_local=float(i), offset_s=2.0, rtt_s=0.01) for i in range(3)]
    exact.append(ClockSample(t_local=3.0, offset_s=9.0, rtt_s=0.01))
    in_zero_mad, rej_zero_mad = reject_outliers(exact, mad_sigma=3.0)
    assert len(in_zero_mad) == 3 and len(rej_zero_mad) == 1 and rej_zero_mad[0].t_local == 3.0


def test_linear_drift_estimation_and_epoch_round_trip() -> None:
    drift = 250e-6
    samples = [ClockSample(t_local=t, offset_s=3.0 + drift * t, rtt_s=0.01) for t in (0.0, 20.0, 40.0, 60.0)]
    samples.append(ClockSample(t_local=80.0, offset_s=99.0, rtt_s=0.01))
    est = estimate_skew_drift(samples, ClockFilterConfig(mad_sigma=3.5))
    assert est.sample_count == 4 and est.rejected_count == 1
    assert math.isclose(est.anchor_local_s, 60.0, rel_tol=1e-12)
    assert math.isclose(est.drift_rate, drift, rel_tol=1e-9)
    assert math.isclose(est.skew_ppm, 250.0, rel_tol=1e-9)
    assert math.isclose(est.offset_s, 3.0 + drift * 60.0, rel_tol=1e-9)
    assert est.residual_rms_s < 1e-12
    assert math.isclose(offset_at(est, 100.0), 3.0 + drift * 100.0, rel_tol=1e-9)
    t_swarm = local_to_swarm(est, 100.0)
    assert math.isclose(swarm_to_local(est, t_swarm), 100.0, rel_tol=1e-12)
    with pytest.raises(ValueError):
        swarm_to_local(SkewEstimate(0.0, 0.0, -1.0, -1e6, 0.0, 2, 0), 10.0)


def test_swarm_clock_tracks_exchanges_and_bounded_history() -> None:
    clock = SwarmClock(ClockFilterConfig(max_rtt_s=0.05, max_history=3))
    with pytest.raises(ValueError):
        clock.to_swarm(10.0)
    assert clock.ingest_exchange(SyncExchange(t1=0.0, t2=1.0, t3=1.0, t4=0.2)) is None
    for t in (10.0, 20.0, 30.0, 40.0):
        est = clock.ingest_exchange(SyncExchange(t1=t, t2=t + 2.005, t3=t + 2.015, t4=t + 0.02))
        assert est is not None
    assert len(clock.samples) == 3
    assert math.isclose(clock.to_local(clock.to_swarm(50.0)), 50.0, rel_tol=1e-12)


def test_zero_mad_keeps_near_identical_offsets_and_tracks_drift() -> None:
    offsets = [2.0, 2.0, 2.0, 2.000001, 2.000002]
    samples = [ClockSample(t_local=float(i), offset_s=o, rtt_s=0.01) for i, o in enumerate(offsets)]
    inliers, rejected = reject_outliers(samples, mad_sigma=3.5)
    assert len(inliers) == 5
    assert rejected == []

    clock = SwarmClock()
    drift = 2e-6
    delay = 0.0045
    est = None
    for sec in range(200):
        t1 = round(float(sec), 4)
        t2 = round(t1 + delay + drift * (t1 + delay), 4)
        t4 = round(t1 + 2.0 * delay, 4)
        est = clock.ingest_exchange(SyncExchange(t1=t1, t2=t2, t3=t2, t4=t4))
    assert est is not None
    assert est.sample_count == 64
    assert est.rejected_count == 0
    assert est.skew_ppm > 1.0



def test_drift_is_capped_at_500_ppm() -> None:
    samples = [ClockSample(t_local=t, offset_s=float(t), rtt_s=0.01) for t in (0.0, 1.0, 2.0)]
    est = estimate_skew_drift(samples)
    assert est.drift_rate == pytest.approx(500e-6, rel=1e-12)
    assert est.skew_ppm == pytest.approx(500.0, rel=1e-12)


def test_exact_mad_consistency_keeps_boundary_offset() -> None:
    offsets = [-1.0, 0.0, 0.0, 0.0, 1.0, 2.223901]
    samples = [ClockSample(t_local=0.0, offset_s=offset_s, rtt_s=0.01) for offset_s in offsets]
    inliers, rejected = reject_outliers(samples, max_rtt_s=1.0, mad_sigma=3.0, min_mad_floor_s=0.0)
    assert len(inliers) == 6
    assert rejected == []
