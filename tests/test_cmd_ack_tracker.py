"""Unit tests for swarm_net.cmd_ack_tracker."""

from __future__ import annotations

import math
import pytest

from swarm_net.cmd_ack_tracker import CmdAckConfig, CmdAckTracker


@pytest.mark.parametrize("bad_timeout", [0.0, -1.0, math.nan, math.inf])
def test_rejects_invalid_timeout(bad_timeout: float) -> None:
    with pytest.raises(ValueError):
        CmdAckTracker(CmdAckConfig(retry_timeout_s=bad_timeout, max_retries=2))


def test_rejects_zero_max_retries() -> None:
    with pytest.raises(ValueError):
        CmdAckTracker(CmdAckConfig(retry_timeout_s=1.0, max_retries=0))


def test_ack_removes_pending_command() -> None:
    tracker = CmdAckTracker(CmdAckConfig(retry_timeout_s=1.0, max_retries=2))
    assert tracker.register(42, 0.0)
    assert tracker.pending_count() == 1
    assert tracker.ack(42)
    assert not tracker.ack(42)
    assert tracker.pending_count() == 0


@pytest.mark.parametrize("now_s", [math.nan, math.inf, -math.inf])
def test_poll_rejects_non_finite_now(now_s: float) -> None:
    tracker = CmdAckTracker(CmdAckConfig(retry_timeout_s=1.0, max_retries=2))
    assert tracker.register(1, 0.0)
    with pytest.raises(ValueError):
        tracker.poll(now_s)
    assert tracker.pending_count() == 1
    assert tracker.poll(1.0).due_retries == [1]


def test_poll_schedules_retries_and_expires_after_max() -> None:
    tracker = CmdAckTracker(CmdAckConfig(retry_timeout_s=1.0, max_retries=2))
    tracker.register(7, 0.0)
    early = tracker.poll(0.5)
    assert early.due_retries == [] and early.failed == []
    assert tracker.poll(1.0).due_retries == [7]
    assert tracker.poll(2.0).due_retries == [7]
    expired = tracker.poll(3.0)
    assert expired.due_retries == []
    assert expired.failed == [7]
    assert tracker.pending_count() == 0
