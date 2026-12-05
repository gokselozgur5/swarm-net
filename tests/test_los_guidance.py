"""Unit tests for 3D L1 LOS path-following and PN intercept guidance."""

import math

import pytest

from swarm_net.los_guidance import (
    LOSConfig,
    compute_cross_track_error,
    compute_l1_lookahead,
    l1_los_guidance,
    pn_intercept_guidance,
)
from swarm_net.models import Vec3


def test_cross_track_error_projection_and_clamping() -> None:
    res = compute_cross_track_error(Vec3(5.0, 3.0, 4.0), Vec3(0.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0))
    assert res.error_m == pytest.approx(5.0)
    assert res.closest_point.x == pytest.approx(5.0)
    assert res.closest_point.y == pytest.approx(0.0)
    assert res.closest_point.z == pytest.approx(0.0)
    assert res.progress == pytest.approx(0.5)
    before = compute_cross_track_error(Vec3(-4.0, 3.0, 0.0), Vec3(0.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0))
    assert before.progress == pytest.approx(0.0)
    assert before.error_m == pytest.approx(5.0)
    degen = compute_cross_track_error(Vec3(1.0, 2.0, 2.0), Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0))
    assert degen.error_m == pytest.approx(3.0)


def test_l1_lookahead_and_guidance_steering() -> None:
    cfg = LOSConfig(lookahead_distance_m=10.0, cruise_speed_mps=12.0, max_accel_mps2=8.0)
    _, lh = compute_l1_lookahead(Vec3(2.0, 6.0, 0.0), Vec3(0.0, 0.0, 0.0), Vec3(50.0, 0.0, 0.0), 10.0)
    assert lh.x == pytest.approx(10.0)
    cmd = l1_los_guidance(Vec3(2.0, 6.0, 0.0), Vec3(12.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), Vec3(50.0, 0.0, 0.0), cfg)
    assert not cmd.arrived
    assert cmd.cross_track_error_m == pytest.approx(6.0)
    assert cmd.accel_cmd.y < 0.0
    assert math.hypot(cmd.velocity_cmd.x, cmd.velocity_cmd.y, cmd.velocity_cmd.z) == pytest.approx(12.0)


def test_l1_los_guidance_arrival_zeros_commands() -> None:
    cfg = LOSConfig(arrival_radius_m=2.0)
    cmd = l1_los_guidance(Vec3(9.0, 0.5, 0.5), Vec3(5.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0), cfg)
    assert cmd.arrived is True
    assert cmd.velocity_cmd == Vec3(0.0, 0.0, 0.0)
    assert cmd.accel_cmd == Vec3(0.0, 0.0, 0.0)
