"""Unit tests for decentralized collision avoidance."""

import unittest

import pytest

from swarm_net.avoidance import (
    AvoidanceConfig,
    _clamp,
    compute_pairwise_repulsion,
    compute_separation_vector,
)
from swarm_net.models import DroneState, Vec3


class TestCollisionAvoidance(unittest.TestCase):
    """Verify repulsion and separation vector invariants."""

    def test_repulsion_magnitude_follows_separation_gap(self) -> None:
        cfg = AvoidanceConfig(safe_distance=10.0, repulsion_gain=1.0, max_force=20.0)
        vec = compute_pairwise_repulsion(Vec3(0.0, 0.0, 0.0), Vec3(4.0, 0.0, 0.0), cfg)
        self.assertEqual(vec, Vec3(-6.0, 0.0, 0.0))

    def test_outside_safe_distance_returns_zero(self) -> None:
        cfg = AvoidanceConfig(safe_distance=5.0)
        vec = compute_pairwise_repulsion(Vec3(0.0, 0.0, 0.0), Vec3(6.0, 0.0, 0.0), cfg)
        self.assertEqual(vec, Vec3(0.0, 0.0, 0.0))

    def test_coincident_positions_return_max_force_fallback(self) -> None:
        cfg = AvoidanceConfig(max_force=8.0)
        vec = compute_pairwise_repulsion(Vec3(1.0, 1.0, 0.0), Vec3(1.0, 1.0, 0.0), cfg)
        self.assertEqual(vec, Vec3(8.0, 0.0, 0.0))

    def test_coincident_pair_receives_opposite_deterministic_separation(self) -> None:
        cfg = AvoidanceConfig(max_force=8.0)
        a = DroneState("a", Vec3(10.0, 10.0, 5.0))
        b = DroneState("b", Vec3(10.0, 10.0, 5.0))
        sep_a = compute_separation_vector(a, [b], cfg)
        sep_b = compute_separation_vector(b, [a], cfg)
        self.assertEqual(sep_a, Vec3(8.0, 0.0, 0.0))
        self.assertEqual(sep_b, Vec3(-8.0, 0.0, 0.0))
        self.assertEqual(compute_separation_vector(a, [b], cfg), sep_a)
        self.assertEqual(compute_separation_vector(b, [a], cfg), sep_b)

    def test_separation_ignores_self_and_dead_drones(self) -> None:
        me = DroneState("d1", Vec3(0.0, 0.0, 0.0))
        dead = DroneState("d2", Vec3(1.0, 0.0, 0.0), alive=False)
        near = DroneState("d3", Vec3(2.0, 0.0, 0.0), alive=True)
        self.assertEqual(compute_separation_vector(me, [me]), Vec3(0.0, 0.0, 0.0))
        self.assertEqual(compute_separation_vector(me, [dead]), Vec3(0.0, 0.0, 0.0))
        expected = compute_separation_vector(me, [near])
        vec = compute_separation_vector(me, [me, dead, near])
        self.assertEqual(vec, expected)
        self.assertLess(vec.x, 0.0)
        self.assertEqual(vec.y, 0.0)
        self.assertEqual(vec.z, 0.0)

    def test_separation_clamps_to_max_force(self) -> None:
        cfg = AvoidanceConfig(safe_distance=10.0, repulsion_gain=50.0, max_force=3.0)
        me = DroneState("d1", Vec3(0.0, 0.0, 0.0))
        near = DroneState("d2", Vec3(0.1, 0.0, 0.0))
        vec = compute_separation_vector(me, [near], cfg)
        self.assertAlmostEqual(abs(vec.x), 3.0, places=5)

    def test_clamp_rejects_non_finite_max_norm(self) -> None:
        self.assertEqual(_clamp(Vec3(3, 0, 0), 2.0), Vec3(2.0, 0.0, 0.0))
        self.assertEqual(_clamp(Vec3(1, 0, 0), 2.0), Vec3(1, 0, 0))
        self.assertEqual(_clamp(Vec3(3, 0, 0), 0.0), Vec3(0.0, 0.0, 0.0))
        with self.assertRaisesRegex(ValueError, "max_norm must be finite"):
            _clamp(Vec3(3, 0, 0), float("nan"))

    def test_non_finite_coordinates_ignored(self) -> None:
        me = DroneState("d1", Vec3(0.0, 0.0, 0.0))
        bad = DroneState("d2", Vec3(float("nan"), 0.0, 0.0))
        vec = compute_separation_vector(me, [bad])
        self.assertEqual(vec, Vec3(0.0, 0.0, 0.0))


def test_pairwise_repulsion_rejects_non_finite_safe_distance() -> None:
    origin = Vec3(0.0, 0.0, 0.0)
    neighbor = Vec3(1.0, 0.0, 0.0)
    finite = compute_pairwise_repulsion(
        origin,
        neighbor,
        AvoidanceConfig(safe_distance=5.0, repulsion_gain=1.5),
    )
    assert finite.x == -6.0
    assert finite.y == 0.0
    assert finite.z == 0.0
    with pytest.raises(ValueError):
        compute_pairwise_repulsion(
            origin,
            neighbor,
            AvoidanceConfig(safe_distance=float("nan"), repulsion_gain=1.5),
        )


def test_pairwise_repulsion_rejects_non_finite_repulsion_gain() -> None:
    origin = Vec3(0.0, 0.0, 0.0)
    neighbor = Vec3(1.0, 0.0, 0.0)
    finite = compute_pairwise_repulsion(
        origin,
        neighbor,
        AvoidanceConfig(safe_distance=5.0, repulsion_gain=1.5),
    )
    assert finite.x == -6.0
    assert finite.y == 0.0
    assert finite.z == 0.0
    with pytest.raises(ValueError):
        compute_pairwise_repulsion(
            origin,
            neighbor,
            AvoidanceConfig(safe_distance=5.0, repulsion_gain=float("nan")),
        )


def test_pairwise_repulsion_rejects_non_finite_max_force() -> None:
    origin = Vec3(0.0, 0.0, 0.0)
    neighbor = Vec3(0.0, 0.0, 0.0)
    finite = compute_pairwise_repulsion(origin, neighbor, AvoidanceConfig())
    assert finite.x == 10.0
    assert finite.y == 0.0
    assert finite.z == 0.0
    with pytest.raises(ValueError):
        compute_pairwise_repulsion(
            origin,
            neighbor,
            AvoidanceConfig(max_force=float("nan")),
        )


def test_pairwise_repulsion_rejects_non_finite_fallback_sign() -> None:
    origin = Vec3(0.0, 0.0, 0.0)
    neighbor = Vec3(0.0, 0.0, 0.0)
    finite = compute_pairwise_repulsion(
        origin, neighbor, AvoidanceConfig(), fallback_sign=1.0
    )
    assert finite.x == 10.0
    assert finite.y == 0.0
    assert finite.z == 0.0
    with pytest.raises(ValueError):
        compute_pairwise_repulsion(
            origin,
            neighbor,
            AvoidanceConfig(),
            fallback_sign=float("nan"),
        )


if __name__ == "__main__":
    unittest.main()
