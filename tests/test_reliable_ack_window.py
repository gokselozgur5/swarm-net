import math

import pytest

from swarm_net.reliable_ack_window import ReliableAckWindow


def test_guards_reject_invalid_config() -> None:
    with pytest.raises(ValueError):
        ReliableAckWindow(0, 100)
    with pytest.raises(ValueError):
        ReliableAckWindow(4, 0)


def test_non_finite_window_size_rejected_and_unit_window_stays_full() -> None:
    with pytest.raises(ValueError):
        ReliableAckWindow(float("nan"), 100)
    win = ReliableAckWindow(1, 100)
    assert win.send(1, 0) == 0
    with pytest.raises(RuntimeError, match="ack window is full"):
        win.send(2, 0)
    assert win.in_flight_len() == 1


def test_non_finite_timeout_rejected_and_finite_timeout_retransmits() -> None:
    with pytest.raises(ValueError):
        ReliableAckWindow(2, float("nan"))
    win = ReliableAckWindow(2, 100)
    win.send(1, 0)
    assert len(win.collect_retransmits(1000)) == 1


def test_send_ack_and_window_full() -> None:
    win = ReliableAckWindow(2, 100)
    s0 = win.send(10, 0)
    s1 = win.send(11, 10)
    with pytest.raises(RuntimeError):
        win.send(12, 20)
    assert win.ack(s0) is True
    assert win.ack(s0) is False
    assert win.in_flight_len() == 1
    assert win.ack(s1) is True
    assert win.in_flight_len() == 0


def test_retransmit_and_duplicate_rx_filter() -> None:
    win = ReliableAckWindow(4, 50)
    s0 = win.send(99, 100)
    assert win.collect_retransmits(149) == []
    due = win.collect_retransmits(150)
    assert len(due) == 1
    assert due[0].seq == s0
    assert due[0].retries == 1
    assert win.accept_rx(7) is True
    assert win.accept_rx(7) is False


@pytest.mark.parametrize("now_ms", [math.nan, math.inf, -math.inf])
def test_send_rejects_non_finite_clock(now_ms: float) -> None:
    win = ReliableAckWindow(4, 100)
    with pytest.raises(ValueError):
        win.send(7, now_ms)
    assert win.in_flight_len() == 0
    seq = win.send(7, 0)
    due = win.collect_retransmits(100)
    assert len(due) == 1
    assert due[0].seq == seq
    assert due[0].payload_id == 7
    assert due[0].retries == 1


@pytest.mark.parametrize("now_ms", [math.nan, math.inf, -math.inf])
def test_collect_retransmits_rejects_non_finite_clock(now_ms: float) -> None:
    win = ReliableAckWindow(4, 100)
    win.send(7, 0)
    with pytest.raises(ValueError):
        win.collect_retransmits(now_ms)
    assert win.collect_retransmits(99) == []
    due = win.collect_retransmits(100)
    assert len(due) == 1
    assert due[0].payload_id == 7
    assert due[0].retries == 1
