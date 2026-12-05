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
