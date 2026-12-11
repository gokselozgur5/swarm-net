"""Python vectors for the Rust orca_step tests."""

import math

from swarm_net.models import Vec3
from swarm_net.orca_step import AgentState, orca_step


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
