"""Python vectors for the Rust orca_step tests."""

import math

import pytest

from swarm_net.models import Vec3
from swarm_net.orca_step import AgentState, _clamp_norm, _cut_plane, _lp3, orca_step


def test_head_on_agents_decelerate_or_deflect() -> None:
    agent = AgentState(
        pos=Vec3(0.0, 0.0, 0.0),
        vel=Vec3(1.0, 0.0, 0.0),
        pref_vel=Vec3(1.0, 0.0, 0.0),
        radius=0.5,
        max_speed=2.0,
    )
    other = AgentState(
        pos=Vec3(0.8, 0.0, 0.0),
        vel=Vec3(-1.0, 0.0, 0.0),
        pref_vel=Vec3(-1.0, 0.0, 0.0),
        radius=0.5,
        max_speed=2.0,
    )
    velocity = orca_step(agent, [other], 1.0)
    assert velocity.x < agent.pref_vel.x


def test_head_on_nan_horizon_returns_negative_two() -> None:
    agent = AgentState(
        pos=Vec3(0.0, 0.0, 0.0),
        vel=Vec3(1.0, 0.0, 0.0),
        pref_vel=Vec3(1.0, 0.0, 0.0),
        radius=0.5,
        max_speed=2.0,
    )
    other = AgentState(
        pos=Vec3(0.8, 0.0, 0.0),
        vel=Vec3(-1.0, 0.0, 0.0),
        pref_vel=Vec3(-1.0, 0.0, 0.0),
        radius=0.5,
        max_speed=2.0,
    )
    velocity = orca_step(agent, [other], math.nan)
    assert velocity.x == -2.0


def test_accumulates_repulsion_across_multiple_closing_neighbors() -> None:
    agent = AgentState(
        pos=Vec3(0.0, 0.0, 0.0),
        vel=Vec3(0.0, 0.0, 0.0),
        pref_vel=Vec3(0.0, 0.0, 0.0),
        radius=0.5,
        max_speed=5.0,
    )
    east = AgentState(
        pos=Vec3(2.0, 0.0, 0.0),
        vel=Vec3(-1.0, 0.0, 0.0),
        pref_vel=Vec3(-1.0, 0.0, 0.0),
        radius=0.5,
        max_speed=5.0,
    )
    north = AgentState(
        pos=Vec3(0.0, 2.0, 0.0),
        vel=Vec3(0.0, -1.0, 0.0),
        pref_vel=Vec3(0.0, -1.0, 0.0),
        radius=0.5,
        max_speed=5.0,
    )
    velocity = orca_step(agent, [east, north], 2.0)
    assert abs(velocity.x + 0.25) < 1e-9
    assert abs(velocity.y + 0.25) < 1e-9


def test_zero_or_negative_speed_limit_returns_zero() -> None:
    stopped = AgentState(
        pos=Vec3(0.0, 0.0, 0.0),
        vel=Vec3(0.0, 0.0, 0.0),
        pref_vel=Vec3(5e-13, 0.0, 0.0),
        radius=0.5,
        max_speed=0.0,
    )
    assert orca_step(stopped, [], 1.0) == Vec3(0.0, 0.0, 0.0)
    negative = AgentState(
        pos=Vec3(0.0, 0.0, 0.0),
        vel=Vec3(0.0, 0.0, 0.0),
        pref_vel=Vec3(1.0, 0.0, 0.0),
        radius=0.5,
        max_speed=-1.0,
    )
    assert orca_step(negative, [], 1.0) == Vec3(0.0, 0.0, 0.0)


def test_negative_radius_returns_preferred_velocity() -> None:
    agent = AgentState(
        pos=Vec3(0.0, 0.0, 0.0),
        vel=Vec3(0.0, 1.0, 0.0),
        pref_vel=Vec3(0.0, 1.0, 0.0),
        radius=-1.0,
        max_speed=2.0,
    )
    neighbor = AgentState(
        pos=Vec3(1.0, 0.0, 0.0),
        vel=Vec3(0.0, 0.0, 0.0),
        pref_vel=Vec3(0.0, 0.0, 0.0),
        radius=-1.0,
        max_speed=2.0,
    )
    velocity = orca_step(agent, [neighbor], 1.0)
    assert velocity == Vec3(0.0, 1.0, 0.0)


def _stopped(radius: float, pref: Vec3, max_speed: float) -> AgentState:
    return AgentState(Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), pref, radius, max_speed)


def test_coincident_agents_separate_along_unit_x() -> None:
    neighbor = AgentState(
        Vec3(1.0, 2.0, 3.0), Vec3(0.0, 0.0, 0.0), Vec3(0.0, 1.0, 0.0), 0.5, 2.0
    )
    agent = AgentState(
        Vec3(1.0, 2.0, 3.0), Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.5, 2.0
    )
    velocity = orca_step(agent, [neighbor], 1.0)
    assert velocity == Vec3(-2.0, 0.0, 0.0)


def test_nan_radius_does_not_open_a_half_plane() -> None:
    agent = _stopped(math.nan, Vec3(0.0, 1.0, 0.0), 2.0)
    blocker = AgentState(
        Vec3(0.2, 0.0, 0.0), Vec3(-1.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.5, 2.0
    )
    assert orca_step(agent, [blocker], 1.0) == Vec3(0.0, 1.0, 0.0)
    nan_neighbor = AgentState(
        Vec3(0.2, 0.0, 0.0), Vec3(-1.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), math.nan, 2.0
    )
    clear = _stopped(0.5, Vec3(1.0, 0.0, 0.0), 2.0)
    assert orca_step(clear, [nan_neighbor], 1.0) == clear.pref_vel


def test_non_finite_state_stays_finite() -> None:
    agent = AgentState(
        Vec3(math.nan, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), 0.5, 2.0
    )
    assert orca_step(agent, [], 1.0) == Vec3(0.0, 0.0, 0.0)
    nan_neighbor = AgentState(
        Vec3(math.inf, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.5, 2.0
    )
    clear = _stopped(0.5, Vec3(1.0, 0.0, 0.0), 2.0)
    assert orca_step(clear, [nan_neighbor], math.inf) == clear.pref_vel


def test_crowded_half_planes_stay_on_the_speed_sphere() -> None:
    agent = AgentState(Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), Vec3(2.0, 2.0, 0.0), 0.5, 1.0)
    blocker = AgentState(
        Vec3(-0.5, 0.0, 0.0), Vec3(-2.0, 0.0, 0.0), Vec3(-2.0, 0.0, 0.0), 0.5, 1.0
    )
    velocity = orca_step(agent, [blocker, blocker, blocker], 1.0)
    assert abs(velocity.x - 1.0) < 1e-6
    assert abs(velocity.y) < 1e-6 and abs(velocity.z) < 1e-6
    assert math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2) <= 1.0 + 1e-9


def test_cut_plane_rejects_w_length_at_or_below_1e_12() -> None:
    direction = Vec3(1.0, 0.0, 0.0)
    eps = 1e-12
    with pytest.raises(ValueError, match="w length must exceed 1e-12"):
        _cut_plane(Vec3(0.0, 0.0, 0.0), Vec3(eps, 0.0, 0.0), direction, 1.0, 1.0)


def test_clamp_norm_rejects_non_finite_max_norm() -> None:
    assert _clamp_norm(Vec3(3, 0, 0), 2.0) == Vec3(2.0, 0.0, 0.0)
    assert _clamp_norm(Vec3(1, 0, 0), 2.0) == Vec3(1, 0, 0)
    assert _clamp_norm(Vec3(3, 0, 0), 0.0) == Vec3(0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="max_norm must be finite"):
        _clamp_norm(Vec3(3, 0, 0), float("nan"))


def test_lp3_rejects_optimum_length_outside_radius_at_or_below_1e_12() -> None:
    assert _lp3([], 1e-15, Vec3(0.0, 0.0, 0.0), False) == (0, Vec3(0.0, 0.0, 0.0))
    assert _lp3([], 1.0, Vec3(1e-12, 0.0, 0.0), False) == (0, Vec3(1e-12, 0.0, 0.0))
    with pytest.raises(ValueError, match="length outside the radius must exceed 1e-12"):
        _lp3([], 1e-15, Vec3(1e-12, 0.0, 0.0), False)
    assert _lp3([], 1e-15, Vec3(1.000001e-12, 0.0, 0.0), False) == (
        0,
        Vec3(1e-15, 0.0, 0.0),
    )
    assert _lp3([], 1e-15, Vec3(1e-11, 0.0, 0.0), False) == (0, Vec3(1e-15, 0.0, 0.0))


def test_clamp_norm_rejects_length_above_max_norm_at_or_below_1e_12() -> None:
    assert _clamp_norm(Vec3(0.0, 0.0, 0.0), 1e-15) == Vec3(0.0, 0.0, 0.0)
    assert _clamp_norm(Vec3(1e-12, 0.0, 0.0), 15.0) == Vec3(1e-12, 0.0, 0.0)
    with pytest.raises(ValueError, match="length above max_norm must exceed 1e-12"):
        _clamp_norm(Vec3(1e-12, 0.0, 0.0), 1e-15)
    assert _clamp_norm(Vec3(1.000001e-12, 0.0, 0.0), 1e-15) == Vec3(1e-15, 0.0, 0.0)
    assert _clamp_norm(Vec3(1e-11, 0.0, 0.0), 1e-15) == Vec3(1e-15, 0.0, 0.0)


def test_horizon_below_tau_floor_is_rejected() -> None:
    me = AgentState(Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 0, 0), 0.5, 2.0)
    neighbor = AgentState(Vec3(2, 0, 0), Vec3(0, 0, 0), Vec3(0, 0, 0), 0.5, 2.0)
    assert orca_step(me, [neighbor], 3.0).x == pytest.approx(0.33333333333333326)
    for horizon in (1e-6, 0.0, -1.0):
        with pytest.raises(ValueError, match="horizon must be at least 1e-3"):
            orca_step(me, [neighbor], horizon)
    assert orca_step(me, [neighbor], 1e-3).x == 1.0
