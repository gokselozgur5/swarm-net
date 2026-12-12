"""Unit tests for blackbox_ring_buffer."""

import pytest

from swarm_net.blackbox_ring_buffer import BlackboxConfig, BlackboxRingBuffer, BlackboxState


def test_rejects_invalid_config() -> None:
    with pytest.raises(ValueError, match="capacity"):
        BlackboxRingBuffer(BlackboxConfig(capacity=0, post_trigger_samples=0))
    with pytest.raises(ValueError, match="post_trigger_samples"):
        BlackboxRingBuffer(BlackboxConfig(capacity=4, post_trigger_samples=5))
    with pytest.raises(ValueError, match="post_trigger_samples"):
        BlackboxRingBuffer(BlackboxConfig(capacity=4, post_trigger_samples=-1))


def test_rejects_non_finite_post_trigger_and_zero_still_freezes() -> None:
    with pytest.raises(ValueError, match="post_trigger_samples must be finite"):
        BlackboxRingBuffer(BlackboxConfig(capacity=4, post_trigger_samples=float("nan")))
    rb: BlackboxRingBuffer[int] = BlackboxRingBuffer(BlackboxConfig(capacity=4, post_trigger_samples=0))
    assert rb.push(1)
    assert rb.trigger()
    assert rb.is_frozen


def test_overwrites_pre_trigger_and_freezes_after_countdown() -> None:
    rb: BlackboxRingBuffer[int] = BlackboxRingBuffer(BlackboxConfig(capacity=5, post_trigger_samples=2))
    for i in range(1, 8):
        assert rb.push(i)
    assert rb.snapshot() == [3, 4, 5, 6, 7]
    assert rb.trigger()
    assert not rb.trigger()
    assert rb.state == BlackboxState.POST_TRIGGER_COUNTDOWN
    assert rb.push(8)
    assert rb.post_trigger_remaining == 1
    assert rb.push(9)
    assert rb.is_frozen
    assert not rb.push(10)
    assert rb.snapshot() == [5, 6, 7, 8, 9]


def test_zero_post_trigger_freezes_immediately_and_resets() -> None:
    rb: BlackboxRingBuffer[int] = BlackboxRingBuffer(BlackboxConfig(capacity=3, post_trigger_samples=0))
    rb.push(10)
    assert rb.trigger()
    assert rb.is_frozen
    assert not rb.push(20)
    rb.reset()
    assert rb.state == BlackboxState.RECORDING
    assert len(rb) == 0
    assert rb.push(30)
    assert rb.snapshot() == [30]
