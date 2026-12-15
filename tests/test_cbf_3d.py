"""Unit tests for 3D Control Barrier Function safety filter."""

import math

import pytest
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


def test_obstacle_barrier_off_boundary_sign_and_limit():
    cbf = CBFSafetyFilter(CBFConfig(alpha=2.0))
    obs_inside = [Obstacle3D(center=(2.0, 0.0, 10.0), radius=3.0)]
    u_in = cbf.filter_velocity((0.0, 0.0, 10.0), (5.0, 0.0, 0.0), obstacles=obs_inside)
    assert math.isclose(u_in[0], -2.5, abs_tol=1e-9)

    obs_outside = [Obstacle3D(center=(4.0, 0.0, 10.0), radius=3.0)]
    u_out = cbf.filter_velocity((0.0, 0.0, 10.0), (5.0, 0.0, 0.0), obstacles=obs_outside)
    assert math.isclose(u_out[0], 1.75, abs_tol=1e-9)

    obs_far = [Obstacle3D(center=(20.0, 0.0, 10.0), radius=3.0)]
    u_far = cbf.filter_velocity((0.0, 0.0, 10.0), (5.0, 0.0, 0.0), obstacles=obs_far)
    assert u_far == (5.0, 0.0, 0.0)


def test_neighbor_barrier_off_boundary_sign_and_limit():
    cbf = CBFSafetyFilter(CBFConfig(alpha=2.0, min_separation=2.0))
    u_in = cbf.filter_velocity((0.0, 0.0, 10.0), (4.0, 0.0, 0.0), neighbors=[(1.0, 0.0, 10.0)])
    assert math.isclose(u_in[0], -3.0, abs_tol=1e-9)

    u_out = cbf.filter_velocity((0.0, 0.0, 10.0), (5.0, 0.0, 0.0), neighbors=[(3.0, 0.0, 10.0)])
    assert math.isclose(u_out[0], 5.0 / 3.0, abs_tol=1e-9)


def test_altitude_barriers_off_boundary_sign_and_limit():
    cbf = CBFSafetyFilter(CBFConfig(alpha=2.0, min_altitude=1.0, max_altitude=50.0))
    u_below = cbf.filter_velocity((0.0, 0.0, 0.5), (0.0, 0.0, -5.0))
    assert math.isclose(u_below[2], 1.0, abs_tol=1e-9)

    u_above_floor = cbf.filter_velocity((0.0, 0.0, 2.0), (0.0, 0.0, -5.0))
    assert math.isclose(u_above_floor[2], -2.0, abs_tol=1e-9)

    u_above_ceil = cbf.filter_velocity((0.0, 0.0, 50.5), (0.0, 0.0, 5.0))
    assert math.isclose(u_above_ceil[2], -1.0, abs_tol=1e-9)

    u_below_ceil = cbf.filter_velocity((0.0, 0.0, 49.0), (0.0, 0.0, 5.0))
    assert math.isclose(u_below_ceil[2], 2.0, abs_tol=1e-9)


def test_two_neighbor_wedge_enforces_all_separation_barriers():
    cfg = CBFConfig()
    cbf = CBFSafetyFilter(cfg)
    pos = (0.0, 0.0, 10.0)
    neighbors = [(1.99, -0.2, 10.0), (-1.99, -0.2, 10.0)]
    u = cbf.filter_velocity(pos, (0.0, -5.0, 0.0), neighbors=neighbors)

    for nbr in neighbors:
        diff = (pos[0] - nbr[0], pos[1] - nbr[1], pos[2] - nbr[2])
        h = diff[0] ** 2 + diff[1] ** 2 + diff[2] ** 2 - cfg.min_separation ** 2
        lhs = 2.0 * (diff[0] * u[0] + diff[1] * u[1] + diff[2] * u[2]) + cfg.alpha * h
        assert lhs >= -1e-6


def test_clamp_speed_non_positive_returns_zero():
    from swarm_net.cbf_3d import clamp_speed

    assert clamp_speed((3.0, 4.0, 0.0), -5.0) == (0.0, 0.0, 0.0)
    assert clamp_speed((3.0, 4.0, 0.0), 0.0) == (0.0, 0.0, 0.0)


def test_clamp_speed_rejects_non_finite_max_speed():
    import pytest
    from swarm_net.cbf_3d import clamp_speed

    assert clamp_speed((3, 0, 0), 2.0) == (2.0, 0.0, 0.0)
    assert clamp_speed((1, 0, 0), 2.0) == (1, 0, 0)
    assert clamp_speed((3, 0, 0), 0.0) == (0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="max_speed must be finite"):
        clamp_speed((3, 0, 0), float("nan"))


def test_filter_velocity_rejects_non_finite_inputs():
    import pytest

    cbf = CBFSafetyFilter()
    with pytest.raises(ValueError, match="finite"):
        cbf.filter_velocity((float("nan"), 0.0, 5.0), (1.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="finite"):
        cbf.filter_velocity((0.0, 0.0, 5.0), (float("inf"), 0.0, 0.0))


def test_project_halfspace_rejects_normal_squared_length_at_or_below_1e_12():
    import pytest
    from swarm_net.cbf_3d import project_halfspace

    assert project_halfspace((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0) == (0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="normal length squared must exceed 1e-12"):
        project_halfspace((0.0, 0.0, 0.0), (1e-6, 0.0, 0.0), 1.0)
    n = math.sqrt(1.000001e-12)
    assert project_halfspace((0.0, 0.0, 0.0), (n, 0.0, 0.0), 1.0) == (
        999999.500000375,
        0.0,
        0.0,
    )
    assert project_halfspace((0.0, 0.0, 0.0), (1e-5, 0.0, 0.0), 1.0) == (
        99999.99999999999,
        0.0,
        0.0,
    )


def test_clamp_speed_rejects_unclamped_speed_at_or_below_1e_12():
    import pytest
    from swarm_net.cbf_3d import clamp_speed

    assert clamp_speed((0.0, 0.0, 0.0), 1e-15) == (0.0, 0.0, 0.0)
    assert clamp_speed((1e-12, 0.0, 0.0), 15.0) == (1e-12, 0.0, 0.0)
    with pytest.raises(ValueError, match="speed above max_speed must exceed 1e-12"):
        clamp_speed((1e-12, 0.0, 0.0), 1e-15)
    assert clamp_speed((1.000001e-12, 0.0, 0.0), 1e-15) == (1e-15, 0.0, 0.0)
    assert clamp_speed((1e-11, 0.0, 0.0), 1e-15) == (1e-15, 0.0, 0.0)


def test_filter_velocity_rejects_altitude_rate_inside_barrier_slop():
    import pytest

    f = CBFSafetyFilter()
    pos = (0.0, 0.0, 0.5)
    assert f.filter_velocity(pos, (0.0, 0.0, 0.0)) == (0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="altitude rate must reach the barrier"):
        f.filter_velocity(pos, (0.0, 0.0, -1e-6))
    assert f.filter_velocity(pos, (0.0, 0.0, -1.0000000000000002e-06)) == (0.0, 0.0, 0.0)
    assert f.filter_velocity(pos, (0.0, 0.0, -1.0)) == (0.0, 0.0, 0.0)


def test_filter_velocity_rejects_ceiling_rate_inside_barrier_slop():
    f = CBFSafetyFilter()
    pos = (0.0, 0.0, 120.0)
    assert f.filter_velocity(pos, (0.0, 0.0, 0.0)) == (0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="ceiling rate must reach the barrier"):
        f.filter_velocity(pos, (0.0, 0.0, 1e-6))
    assert f.filter_velocity(pos, (0.0, 0.0, 1.0000000000000002e-06)) == (0.0, 0.0, 0.0)
    assert f.filter_velocity(pos, (0.0, 0.0, 1.0)) == (0.0, 0.0, 0.0)


def test_filter_velocity_rejects_separation_rate_inside_barrier_slop():
    f = CBFSafetyFilter()
    pos = (0.0, 0.0, 10.0)
    nbrs = [(2.0, 0.0, 10.0)]
    assert f.filter_velocity(pos, (0.0, 0.0, 0.0), neighbors=nbrs) == (0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="separation rate must reach the barrier"):
        f.filter_velocity(pos, (2.5e-7, 0.0, 0.0), neighbors=nbrs)
    assert (
        f.filter_velocity(pos, (2.5000000000000004e-07, 0.0, 0.0), neighbors=nbrs)
        == (0.0, 0.0, 0.0)
    )
    assert f.filter_velocity(pos, (1.0, 0.0, 0.0), neighbors=nbrs) == (0.0, 0.0, 0.0)


def test_filter_velocity_rejects_obstacle_rate_inside_barrier_slop():
    f = CBFSafetyFilter()
    pos = (0.0, 0.0, 10.0)
    obs = [Obstacle3D((2.0, 0.0, 10.0), 2.0)]
    assert f.filter_velocity(pos, (0.0, 0.0, 0.0), obstacles=obs) == (0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="obstacle rate must reach the barrier"):
        f.filter_velocity(pos, (2.5e-7, 0.0, 0.0), obstacles=obs)
    assert (
        f.filter_velocity(pos, (2.5000000000000004e-07, 0.0, 0.0), obstacles=obs)
        == (0.0, 0.0, 0.0)
    )
    assert f.filter_velocity(pos, (1.0, 0.0, 0.0), obstacles=obs) == (0.0, 0.0, 0.0)
