import pytest

from swarm_net.token_ring_barrier import (
    BarrierConfig,
    BarrierState,
    TokenRingBarrier,
)


def test_rejects_zero_quorum_and_invalid_timeout() -> None:
    with pytest.raises(ValueError):
        TokenRingBarrier(BarrierConfig(quorum_size=0, timeout_sec=1.0))
    with pytest.raises(ValueError):
        TokenRingBarrier(BarrierConfig(quorum_size=2, timeout_sec=-0.5))


def test_rejects_non_finite_quorum_and_quorum_one_releases() -> None:
    with pytest.raises(ValueError, match="quorum_size must be finite"):
        TokenRingBarrier(BarrierConfig(quorum_size=float("nan"), timeout_sec=5.0))
    barrier = TokenRingBarrier(BarrierConfig(quorum_size=1, timeout_sec=5.0))
    assert barrier.arrive(1, 0.1) == BarrierState.RELEASED_BY_QUORUM


def test_releases_on_quorum_and_advances_phase() -> None:
    barrier = TokenRingBarrier(BarrierConfig(quorum_size=2, timeout_sec=5.0), 0.0)
    assert barrier.arrive(1, 1.0) == BarrierState.WAITING
    assert barrier.arrive(1, 1.5) == BarrierState.WAITING
    assert barrier.arrived_count == 1
    assert barrier.arrive(2, 2.0) == BarrierState.RELEASED_BY_QUORUM
    assert barrier.phase == 1
    assert barrier.arrived_count == 0


def test_releases_on_timeout() -> None:
    barrier = TokenRingBarrier(BarrierConfig(quorum_size=3, timeout_sec=2.0), 10.0)
    assert barrier.arrive(1, 11.0) == BarrierState.WAITING
    assert barrier.poll(12.0) == BarrierState.RELEASED_BY_TIMEOUT
    assert barrier.arrive(2, 12.0) == BarrierState.RELEASED_BY_TIMEOUT
    assert barrier.phase == 1


def test_rejects_non_finite_poll_and_still_releases_on_timeout() -> None:
    barrier = TokenRingBarrier(
        BarrierConfig(quorum_size=2, timeout_sec=1.0), start_time_sec=0.0
    )
    with pytest.raises(ValueError):
        barrier.poll(float("nan"))
    assert barrier.poll(1.0) == BarrierState.RELEASED_BY_TIMEOUT
    assert barrier.phase == 0
