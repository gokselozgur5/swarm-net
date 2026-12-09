import pytest

from swarm_net.reliable_ack_window import ReliableAckWindow


def test_guards_reject_invalid_config() -> None:
    with pytest.raises(ValueError):
        ReliableAckWindow(0, 100)
    with pytest.raises(ValueError):
        ReliableAckWindow(4, 0)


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
