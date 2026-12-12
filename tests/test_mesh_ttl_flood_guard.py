import math

import pytest

from swarm_net.mesh_ttl_flood_guard import FloodDecision, MeshTtlFloodGuard


def test_zero_capacity_and_zero_ttl_guards() -> None:
    with pytest.raises(ValueError, match="capacity"):
        MeshTtlFloodGuard(0)
    with pytest.raises(ValueError, match="ttl"):
        MeshTtlFloodGuard.validate_ttl(0)
    assert MeshTtlFloodGuard.validate_ttl(3) == 3


def test_forward_duplicate_and_expired() -> None:
    guard = MeshTtlFloodGuard(4)
    assert len(guard) == 0
    assert guard.evaluate(1, 10, 3) == FloodDecision(True, 2, "forward")
    assert guard.evaluate(1, 10, 3) == FloodDecision(False, None, "duplicate")
    assert guard.evaluate(2, 20, 0) == FloodDecision(False, None, "expired")
    assert len(guard) == 1


def test_fifo_eviction() -> None:
    guard = MeshTtlFloodGuard(2)
    assert guard.evaluate(1, 1, 2).forward is True
    assert guard.evaluate(1, 2, 2).forward is True
    assert guard.evaluate(1, 3, 2).forward is True
    assert len(guard) == 2
    assert guard.evaluate(1, 1, 2).forward is True
    assert guard.evaluate(1, 3, 2).reason == "duplicate"


def test_non_finite_capacity_rejected_and_capacity_two_still_evicts() -> None:
    with pytest.raises(ValueError, match="finite"):
        MeshTtlFloodGuard(float("nan"))
    guard = MeshTtlFloodGuard(2)
    assert guard.evaluate(1, 1, 2).forward is True
    assert guard.evaluate(1, 2, 2).forward is True
    assert guard.evaluate(1, 3, 2).forward is True
    assert len(guard) == 2


def test_non_finite_ttl_rejected_and_finite_still_forwards() -> None:
    guard = MeshTtlFloodGuard(4)
    with pytest.raises(ValueError, match="finite"):
        guard.evaluate(1, 11, math.nan)
    with pytest.raises(ValueError, match="finite"):
        MeshTtlFloodGuard.validate_ttl(math.nan)
    assert guard.evaluate(1, 10, 3) == FloodDecision(True, 2, "forward")
