"""Unit tests for 3D Reynolds boids flocking controller."""

import math

import pytest

from swarm_net.boids_flocking_3d import (
    BoidState3d,
    BoidsConfig3d,
    _clamp_speed,
    compute_flocking_velocity,
)


def test_invalid_config_and_nan_guards() -> None:
    cfg = BoidsConfig3d(max_speed=0.0)
    boids = [BoidState3d(pos=(0.0, 0.0, 0.0), vel=(1.0, 0.0, 0.0))]
    assert compute_flocking_velocity(0, boids, cfg) is None
    nan_boids = [BoidState3d(pos=(float("nan"), 0.0, 0.0), vel=(0.0, 0.0, 0.0))]
    assert compute_flocking_velocity(0, nan_boids, BoidsConfig3d()) is None


def test_separation_and_speed_clamp() -> None:
    cfg = BoidsConfig3d()
    boids = [
        BoidState3d(pos=(0.0, 0.0, 0.0), vel=(0.0, 0.0, 0.0)),
        BoidState3d(pos=(0.5, 0.0, 0.0), vel=(0.0, 0.0, 0.0)),
    ]
    v = compute_flocking_velocity(0, boids, cfg)
    assert v is not None and v[0] < 0.0
    assert math.sqrt(sum(c * c for c in v)) <= cfg.max_speed + 1e-9


def test_clamp_speed_rejects_non_finite_max_speed() -> None:
    assert _clamp_speed((3, 0, 0), 2.0) == (2.0, 0.0, 0.0)
    assert _clamp_speed((1, 0, 0), 2.0) == (1, 0, 0)
    assert _clamp_speed((3, 0, 0), 0.0) == (0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="max_speed must be finite"):
        _clamp_speed((3, 0, 0), float("nan"))


def test_outside_neighbor_radius_ignored() -> None:
    cfg = BoidsConfig3d()
    boids = [
        BoidState3d(pos=(0.0, 0.0, 0.0), vel=(1.0, 0.0, 0.0)),
        BoidState3d(pos=(50.0, 0.0, 0.0), vel=(0.0, 4.0, 0.0)),
    ]
    v = compute_flocking_velocity(0, boids, cfg)
    assert v == (1.0, 0.0, 0.0)
