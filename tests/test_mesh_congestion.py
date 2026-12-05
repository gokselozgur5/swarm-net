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


def test_priority_queue_strict_ordering_and_fifo_per_class() -> None:
    q = PriorityPacketQueue(max_packets=10, max_bytes=4096)
    q.push(MeshPacket("vid-1", TrafficClass.VIDEO, 200, 0.0))
    q.push(MeshPacket("tel-1", TrafficClass.TELEMETRY, 100, 0.0))
    q.push(MeshPacket("ctl-1", TrafficClass.CONTROL, 80, 0.0))
    q.push(MeshPacket("hb-1", TrafficClass.HEARTBEAT, 40, 0.0))
    q.push(MeshPacket("ctl-2", TrafficClass.CONTROL, 80, 0.0))
    order = []
    while (pkt := q.pop_highest()) is not None:
        order.append(pkt.packet_id)
    assert order == ["hb-1", "ctl-1", "ctl-2", "tel-1", "vid-1"]


def test_priority_queue_preempts_lowest_priority_without_corrupting_peers() -> None:
    q = PriorityPacketQueue(max_packets=3, max_bytes=500, allow_preemption=True)
    assert q.push(MeshPacket("ctl-1", TrafficClass.CONTROL, 150, 0.0))[0]
    assert q.push(MeshPacket("tel-1", TrafficClass.TELEMETRY, 100, 0.0))[0]
    assert q.push(MeshPacket("vid-1", TrafficClass.VIDEO, 150, 0.0))[0]
    accepted, evicted = q.push(MeshPacket("hb-1", TrafficClass.HEARTBEAT, 120, 0.0))
    assert accepted
    assert [p.packet_id for p in evicted] == ["vid-1"]
    accepted_vid, evicted_vid = q.push(MeshPacket("vid-2", TrafficClass.VIDEO, 100, 0.0))
    assert not accepted_vid and evicted_vid == []
    q_strict = PriorityPacketQueue(max_packets=1, max_bytes=200, allow_preemption=False)
    assert q_strict.push(MeshPacket("vid-a", TrafficClass.VIDEO, 100, 0.0))[0]
    assert not q_strict.push(MeshPacket("hb-a", TrafficClass.HEARTBEAT, 50, 0.0))[0]
