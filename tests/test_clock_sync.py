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
