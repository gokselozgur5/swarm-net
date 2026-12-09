"""Contracts for nested in-memory data values."""

from swarm_net import models
from swarm_net.geofence import _finite_corner


def test_repeated_identity_is_distinguished_from_absent_input(monkeypatch):
    # Simulate the identity collision using two ordinary, finite containers.
    monkeypatch.setattr(models, "id", lambda _: 1, raising=False)
    assert models._opened_number([[2]]) is not None
    assert models._opened_number([[2]]) != 2
    assert models._opened_number(None) is None
    assert _finite_corner([[models.Vec3(1, 2, 3)]]) is None


def test_nested_validation_preserves_finite_and_shared_inputs():
    shared = (frozenset({3}),)
    nested = shared
    for _ in range(64):
        nested = [nested]
    assert models._opened_number(nested) == 3
    assert models._opened_number(shared) == 3
    assert _finite_corner(models.Vec3(shared, shared, shared)) == models.Vec3(3, 3, 3)
    for malformed in ([], (2, 3)):
        assert models._opened_number(malformed) is malformed


def test_large_int_does_not_raise_overflow_in_validators():
    huge = 10**400
    assert models.Vec3(huge, 0.0, 0.0).is_finite() is False
    task = models.Task(task_id="t1", target=models.Vec3(0.0, 0.0, 0.0), priority=huge)
    assert task.priority_is_real() is False
