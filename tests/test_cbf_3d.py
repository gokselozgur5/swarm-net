"""Unit tests for 3D Control Barrier Function safety filter."""

import math
from swarm_net.cbf_3d import CBFConfig, CBFSafetyFilter, Obstacle3D


def test_nominal_velocity_preserved_when_safe():
    cbf = CBFSafetyFilter(CBFConfig(max_speed=20.0))
    u = cbf.filter_velocity((0.0, 0.0, 10.0), (5.0, -3.0, 1.0))
    assert u == (5.0, -3.0, 1.0)


def test_obstacle_repulsion_blocks_head_on_collision():
    cbf = CBFSafetyFilter(CBFConfig(alpha=2.0))
    obs = [Obstacle3D(center=(3.0, 0.0, 10.0), radius=3.0)]
    u = cbf.filter_velocity((0.0, 0.0, 10.0), (5.0, 0.0, 0.0), obstacles=obs)
    assert u[0] <= 0.0 + 1e-9


def test_neighbor_separation_enforced():
    cbf = CBFSafetyFilter(CBFConfig(alpha=2.0, min_separation=2.0))
    u = cbf.filter_velocity((0.0, 0.0, 10.0), (4.0, 0.0, 0.0), neighbors=[(2.0, 0.0, 10.0)])
    assert u[0] <= 0.0 + 1e-9


def test_altitude_floor_and_ceiling():
    cbf = CBFSafetyFilter(CBFConfig(alpha=2.0, min_altitude=1.0, max_altitude=50.0))
    u_low = cbf.filter_velocity((0.0, 0.0, 1.0), (0.0, 0.0, -5.0))
    assert u_low[2] >= -1e-9
    u_high = cbf.filter_velocity((0.0, 0.0, 50.0), (0.0, 0.0, 5.0))
    assert u_high[2] <= 1e-9


def test_max_speed_clamping():
    cbf = CBFSafetyFilter(CBFConfig(max_speed=10.0))
    u = cbf.filter_velocity((0.0, 0.0, 10.0), (30.0, 40.0, 0.0))
    assert math.isclose(math.sqrt(u[0] ** 2 + u[1] ** 2 + u[2] ** 2), 10.0, rel_tol=1e-6)
