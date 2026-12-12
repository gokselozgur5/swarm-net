"""Unit tests for swarm_net.mesh_qos_queue."""

import pytest

from swarm_net.mesh_qos_queue import MeshQosQueue, QosPacket, QosPriority


def _pkt(packet_id: int, priority: QosPriority, size: int) -> QosPacket:
    return QosPacket(packet_id=packet_id, priority=priority, payload=b"x" * size)


def test_rejects_zero_capacity_and_enforces_limit() -> None:
    with pytest.raises(ValueError):
        MeshQosQueue(0)
    queue = MeshQosQueue(1)
    queue.enqueue(_pkt(1, QosPriority.COMMAND, 4))
    with pytest.raises(OverflowError):
        queue.enqueue(_pkt(2, QosPriority.COMMAND, 4))
    assert len(queue) == 1


def test_rejects_non_finite_max_per_class() -> None:
    with pytest.raises(ValueError):
        MeshQosQueue(float("nan"))


def test_strict_priority_dequeue_order() -> None:
    queue = MeshQosQueue(4)
    queue.enqueue(_pkt(1, QosPriority.BULK, 8))
    queue.enqueue(_pkt(2, QosPriority.TELEMETRY, 8))
    queue.enqueue(_pkt(3, QosPriority.COMMAND, 8))
    assert queue.dequeue().packet_id == 3
    assert queue.dequeue().packet_id == 2
    assert queue.dequeue().packet_id == 1
    assert queue.dequeue() is None


def test_byte_budget_limits_batch() -> None:
    queue = MeshQosQueue(4)
    queue.enqueue(_pkt(1, QosPriority.COMMAND, 10))
    queue.enqueue(_pkt(2, QosPriority.TELEMETRY, 10))
    queue.enqueue(_pkt(3, QosPriority.BULK, 10))
    batch = queue.dequeue_budget(20)
    assert [pkt.packet_id for pkt in batch] == [1, 2]
    assert len(queue) == 1


def test_dequeue_budget_rejects_non_finite_budget() -> None:
    queue = MeshQosQueue(4)
    queue.enqueue(QosPacket(1, QosPriority.COMMAND, b"abcd"))
    with pytest.raises(ValueError):
        queue.dequeue_budget(float("nan"))
    assert len(queue) == 1
    assert queue.dequeue_budget(3) == []
    assert len(queue) == 1
    batch = queue.dequeue_budget(8)
    assert [pkt.packet_id for pkt in batch] == [1]
    assert len(queue) == 0
