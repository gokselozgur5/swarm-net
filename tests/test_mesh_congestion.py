"""Unit tests for swarm mesh congestion control and priority QoS dropper."""

import math
import pytest

from swarm_net.mesh_congestion import (
    CongestionConfig,
    MeshCongestionController,
    MeshPacket,
    PriorityPacketQueue,
    TokenBucket,
    TrafficClass,
    validate_congestion_config,
    validate_packet,
)


def test_validation_rejects_invalid_config_and_packets() -> None:
    validate_congestion_config(CongestionConfig())
    for bad_cfg in (
        CongestionConfig(rate_bytes_per_s=0.0),
        CongestionConfig(burst_bytes=-10.0),
        CongestionConfig(rate_bytes_per_s=math.nan),
        CongestionConfig(max_queue_packets=0),
        CongestionConfig(max_queue_bytes=0),
    ):
        with pytest.raises(ValueError):
            validate_congestion_config(bad_cfg)
    for bad_pkt in (
        MeshPacket(" ", TrafficClass.HEARTBEAT, 32, 0.0),
        MeshPacket("p1", TrafficClass.CONTROL, 0, 0.0),
        MeshPacket("p2", TrafficClass.VIDEO, 64, -0.1),
    ):
        with pytest.raises(ValueError):
            validate_packet(bad_pkt)


def test_token_bucket_refill_cap_and_monotonic_clock() -> None:
    bucket = TokenBucket(rate_bytes_per_s=1000.0, burst_bytes=1500.0)
    assert math.isclose(bucket.refill(1.0), 1500.0)
    assert bucket.consume(1200)
    assert math.isclose(bucket.available_bytes, 300.0)
    assert not bucket.consume(400)
    assert math.isclose(bucket.refill(1.5), 800.0)
    assert math.isclose(bucket.refill(10.0), 1500.0)
    with pytest.raises(ValueError):
        bucket.refill(9.5)
