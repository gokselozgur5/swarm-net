"""Unit tests for 3D Reynolds boids flocking controller."""

import math
from swarm_net.boids_flocking_3d import BoidsConfig3d, BoidState3d, compute_flocking_velocity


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


def test_outside_neighbor_radius_ignored() -> None:
    cfg = BoidsConfig3d()
    boids = [
        BoidState3d(pos=(0.0, 0.0, 0.0), vel=(1.0, 0.0, 0.0)),
        BoidState3d(pos=(50.0, 0.0, 0.0), vel=(0.0, 4.0, 0.0)),
    ]
    v = compute_flocking_velocity(0, boids, cfg)
    assert v == (1.0, 0.0, 0.0)
