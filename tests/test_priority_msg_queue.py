"""Unit tests for PriorityMsgQueue."""

import pytest

from swarm_net.priority_msg_queue import PriorityMsgQueue


def test_zero_capacity_raises() -> None:
    with pytest.raises(ValueError):
        PriorityMsgQueue(0)


def test_pops_highest_priority_with_fifo_tie_breaking() -> None:
    q = PriorityMsgQueue(4)
    assert q.push(1, "low") is None
    assert q.push(5, "high-1") is None
    assert q.push(5, "high-2") is None
    assert q.pop().payload == "high-1"
    assert q.pop().payload == "high-2"
    assert q.pop().payload == "low"
    assert q.pop() is None


def test_drops_lowest_priority_when_full() -> None:
    q = PriorityMsgQueue(2)
    q.push(2, "mid")
    q.push(1, "low")
    evicted = q.push(5, "high")
    assert evicted is not None and evicted.payload == "low"
    rejected = q.push(2, "equal-incoming")
    assert rejected is not None and rejected.payload == "equal-incoming"
    assert q.dropped_count == 2
    assert q.pop().payload == "high"
    assert q.pop().payload == "mid"
