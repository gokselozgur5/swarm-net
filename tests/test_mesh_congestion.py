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


def test_controller_shaping_budget_drop_and_deterministic_stats() -> None:
    cfg = CongestionConfig(
        rate_bytes_per_s=500.0,
        burst_bytes=600.0,
        max_queue_packets=4,
        max_queue_bytes=2000,
    )
    ctrl = MeshCongestionController(cfg)
    rep1 = ctrl.step(
        now_s=0.0,
        packets=[
            MeshPacket("vid-huge", TrafficClass.VIDEO, 700, 0.0),
            MeshPacket("vid-1", TrafficClass.VIDEO, 400, 0.0),
            MeshPacket("tel-1", TrafficClass.TELEMETRY, 300, 0.0),
            MeshPacket("hb-1", TrafficClass.HEARTBEAT, 100, 0.0),
        ],
    )
    assert [p.packet_id for p in rep1.forwarded] == ["hb-1", "tel-1"]
    assert rep1.dropped_packet_ids == ("vid-huge",)
    assert rep1.stats.queued_packets == 1
    assert rep1.stats.per_class[TrafficClass.VIDEO].dropped_budget == 1
    rep2 = ctrl.step(now_s=0.4, packets=[MeshPacket("ctl-1", TrafficClass.CONTROL, 250, 0.4)])
    assert [p.packet_id for p in rep2.forwarded] == ["ctl-1"]
    assert rep2.stats.queued_packets == 1
    rep3 = ctrl.step(now_s=1.0)
    assert [p.packet_id for p in rep3.forwarded] == ["vid-1"]
    assert rep3.stats.total_forwarded == 4
    assert rep3.stats.total_dropped == 1
    assert rep3.stats.bytes_forwarded == 1050
    assert rep3.stats.bytes_dropped == 700


def test_packet_timestamps_do_not_drive_token_bucket_clock() -> None:
    ctrl = MeshCongestionController()
    ctrl.step(1.0)
    assert ctrl.enqueue(MeshPacket("hb-late", TrafficClass.HEARTBEAT, 32, 0.99, source_id="d2"))
    rep_late = ctrl.step(
        2.0,
        [
            MeshPacket("ctl-now", TrafficClass.CONTROL, 64, 2.0, source_id="d1"),
            MeshPacket("ctl-ooo", TrafficClass.CONTROL, 64, 1.95, source_id="d2"),
        ],
    )
    assert [p.packet_id for p in rep_late.forwarded] == ["hb-late", "ctl-now", "ctl-ooo"]

    ctrl_future = MeshCongestionController()
    rep_future = ctrl_future.step(1.0, [MeshPacket("hb-future", TrafficClass.HEARTBEAT, 32, 1.2, source_id="d3")])
    assert [p.packet_id for p in rep_future.forwarded] == ["hb-future"]

    ctrl_skew = MeshCongestionController()
    rep_skew = ctrl_skew.step(1.0, [MeshPacket("tel-skew", TrafficClass.TELEMETRY, 64, 1e9, source_id="d4")])
    assert [p.packet_id for p in rep_skew.forwarded] == ["tel-skew"]
    for t in (1.0, 2.0, 60.0, 3600.0):
        rep = ctrl_skew.step(t, [MeshPacket(f"hb-{t}", TrafficClass.HEARTBEAT, 32, t, source_id="d1")])
        assert [p.packet_id for p in rep.forwarded] == [f"hb-{t}"]
        assert ctrl_skew.drain(t) == []


def test_priority_queue_rejects_non_finite_max_packets() -> None:
    p1 = MeshPacket("p1", TrafficClass.TELEMETRY, 10, 0.0)
    p2 = MeshPacket("p2", TrafficClass.TELEMETRY, 10, 0.0)
    q = PriorityPacketQueue(max_packets=1, max_bytes=1000, allow_preemption=False)
    assert q.push(p1)[0] is True
    assert q.push(p2)[0] is False
    assert q.total_packets == 1
    with pytest.raises(ValueError):
        PriorityPacketQueue(max_packets=float("nan"), max_bytes=1000, allow_preemption=False)


def test_priority_queue_rejects_non_finite_max_bytes() -> None:
    p1 = MeshPacket("p1", TrafficClass.TELEMETRY, 10, 0.0)
    p2 = MeshPacket("p2", TrafficClass.TELEMETRY, 10, 0.0)
    q = PriorityPacketQueue(max_packets=8, max_bytes=10, allow_preemption=False)
    assert q.push(p1)[0] is True
    assert q.push(p2)[0] is False
    assert q.total_bytes == 10
    with pytest.raises(ValueError):
        PriorityPacketQueue(max_packets=8, max_bytes=float("nan"), allow_preemption=False)


def test_validate_congestion_config_rejects_non_finite_max_queue_bytes() -> None:
    validate_congestion_config(CongestionConfig(max_queue_bytes=10))
    with pytest.raises(ValueError):
        validate_congestion_config(CongestionConfig(max_queue_bytes=float("nan")))


def test_validate_congestion_config_rejects_non_finite_max_queue_packets() -> None:
    validate_congestion_config(CongestionConfig(max_queue_packets=1))
    with pytest.raises(ValueError):
        validate_congestion_config(CongestionConfig(max_queue_packets=float("nan")))
