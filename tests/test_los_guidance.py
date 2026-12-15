"""Unit tests for 3D L1 LOS path-following and PN intercept guidance."""

import math

import pytest

from swarm_net.los_guidance import (
    LOSConfig,
    _clamp_norm,
    compute_cross_track_error,
    compute_l1_lookahead,
    l1_los_guidance,
    pn_intercept_guidance,
)
from swarm_net.models import Vec3


def test_cross_track_error_rejects_segment_len_sq_at_or_below_eps() -> None:
    pos = Vec3(1.0, 0.0, 0.0)
    seg_start = Vec3(0.0, 0.0, 0.0)

    res = compute_cross_track_error(pos, seg_start, Vec3(0.0, 0.0, 0.0))
    assert res.error_m == 1.0
    assert res.closest_point == Vec3(0.0, 0.0, 0.0)
    assert res.progress == 1.0

    with pytest.raises(ValueError, match="segment length squared must exceed 1e-9"):
        compute_cross_track_error(pos, seg_start, Vec3(3.1622776601683795e-05, 0.0, 0.0))

    res = compute_cross_track_error(pos, seg_start, Vec3(3.16227766016838e-05, 0.0, 0.0))
    assert res.error_m == 0.9999683772233983
    assert res.closest_point.x == 3.16227766016838e-05
    assert res.closest_point.y == 0.0
    assert res.closest_point.z == 0.0
    assert res.progress == 1.0

    res = compute_cross_track_error(pos, seg_start, Vec3(1.0, 0.0, 0.0))
    assert res.error_m == 0.0
    assert res.closest_point.x == 1.0
    assert res.progress == 1.0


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


def test_l1_los_guidance_antiparallel_velocity_commands_saturated_turn() -> None:
    cfg = LOSConfig()
    cases = [
        (Vec3(50.0, 0.0, 0.0), Vec3(-10.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), Vec3(100.0, 0.0, 0.0)),
        (Vec3(1.0, 0.0, 0.0), Vec3(-10.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), Vec3(100.0, 0.0, 0.0)),
        (Vec3(0.0, 0.0, 50.0), Vec3(0.0, 0.0, -5.0), Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 100.0)),
    ]
    for pos, vel, seg_start, seg_end in cases:
        cmd = l1_los_guidance(pos, vel, seg_start, seg_end, cfg)
        accel_mag = math.hypot(cmd.accel_cmd.x, cmd.accel_cmd.y, cmd.accel_cmd.z)
        v_mag = math.hypot(vel.x, vel.y, vel.z)
        expected_mag = min(2.0 * v_mag * v_mag / cfg.lookahead_distance_m, cfg.max_accel_mps2)
        assert accel_mag == pytest.approx(expected_mag)
        dot_v = cmd.accel_cmd.x * vel.x + cmd.accel_cmd.y * vel.y + cmd.accel_cmd.z * vel.z
        assert dot_v == pytest.approx(0.0, abs=1e-9)


def test_short_remaining_segment_limits_l1_gain() -> None:
    cfg = LOSConfig(lookahead_distance_m=15.0, max_accel_mps2=100.0)
    cmd = l1_los_guidance(
        Vec3(99.0, 2.0, 0.0), Vec3(10.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), Vec3(100.0, 0.0, 0.0), cfg,
    )
    assert cmd.accel_cmd.x == pytest.approx(0.0, abs=1e-12)
    assert cmd.accel_cmd.y == pytest.approx(-320.0 / (3.0 * math.sqrt(5.0)), rel=1e-12)
    assert cmd.accel_cmd.z == pytest.approx(0.0, abs=1e-12)


def test_creeping_speed_uses_l1_acceleration() -> None:
    cfg = LOSConfig(lookahead_distance_m=15.0, max_accel_mps2=100.0)
    cmd = l1_los_guidance(
        Vec3(20.0, 5.0, 0.0), Vec3(5e-4, 0.0, 0.0),
        Vec3(0.0, 0.0, 0.0), Vec3(200.0, 0.0, 0.0), cfg,
    )
    assert cmd.accel_cmd.x == pytest.approx(0.0, abs=1e-12)
    assert cmd.accel_cmd.y == pytest.approx(-1.0e-7 / 9.0, rel=1e-9)
    assert cmd.accel_cmd.z == pytest.approx(0.0, abs=1e-12)


def test_pn_intercept_collinear_collision_course() -> None:
    cmd = pn_intercept_guidance(
        Vec3(0.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0),
        Vec3(100.0, 0.0, 0.0), Vec3(-5.0, 0.0, 0.0),
    )
    assert cmd.range_m == pytest.approx(100.0)
    assert cmd.closing_speed_mps == pytest.approx(15.0)
    assert cmd.los_rate_rad_s == pytest.approx(0.0)
    assert cmd.accel_cmd == Vec3(0.0, 0.0, 0.0)


def test_pn_intercept_3d_crossing_target_and_clamping() -> None:
    cfg = LOSConfig(nav_gain=3.0, max_accel_mps2=10.0, cruise_speed_mps=12.0)
    cmd = pn_intercept_guidance(
        Vec3(0.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0),
        Vec3(100.0, 0.0, 0.0), Vec3(0.0, 4.0, 3.0), cfg,
    )
    assert cmd.los_rate_rad_s == pytest.approx(0.05)
    assert cmd.accel_cmd.x == pytest.approx(0.0)
    assert cmd.accel_cmd.y == pytest.approx(1.2)
    assert cmd.accel_cmd.z == pytest.approx(0.9)
    tight = LOSConfig(nav_gain=10.0, max_accel_mps2=1.0)
    clamped = pn_intercept_guidance(
        Vec3(0.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0),
        Vec3(100.0, 0.0, 0.0), Vec3(0.0, 4.0, 3.0), tight,
    )
    assert math.hypot(clamped.accel_cmd.x, clamped.accel_cmd.y, clamped.accel_cmd.z) == pytest.approx(1.0)


def test_pn_intercept_zero_range_and_opening_fallback() -> None:
    at_target = pn_intercept_guidance(
        Vec3(5.0, 5.0, 5.0), Vec3(1.0, 0.0, 0.0),
        Vec3(5.0, 5.0, 5.0), Vec3(0.0, 0.0, 0.0),
    )
    assert at_target.range_m == pytest.approx(0.0)
    assert at_target.accel_cmd == Vec3(0.0, 0.0, 0.0)
    opening = pn_intercept_guidance(
        Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0),
        Vec3(10.0, 0.0, 0.0), Vec3(5.0, 0.0, 0.0),
    )
    assert opening.velocity_cmd.x == pytest.approx(12.0)
    assert opening.accel_cmd.x > 0.0


def test_pn_intercept_rejects_range_at_or_below_eps() -> None:
    origin = Vec3(0.0, 0.0, 0.0)
    zero_vel = Vec3(0.0, 0.0, 0.0)

    cmd = pn_intercept_guidance(origin, zero_vel, origin, zero_vel)
    assert cmd.velocity_cmd == Vec3(0.0, 0.0, 0.0)
    assert cmd.accel_cmd == Vec3(0.0, 0.0, 0.0)
    assert cmd.closing_speed_mps == 0.0
    assert cmd.los_rate_rad_s == 0.0
    assert cmd.range_m == 0.0

    with pytest.raises(ValueError, match="range must exceed 1e-9"):
        pn_intercept_guidance(origin, zero_vel, Vec3(1e-9, 0.0, 0.0), zero_vel)

    cmd = pn_intercept_guidance(origin, zero_vel, Vec3(1.000001e-9, 0.0, 0.0), zero_vel)
    assert cmd.velocity_cmd == Vec3(12.0, 0.0, 0.0)
    assert cmd.accel_cmd == Vec3(10.0, 0.0, 0.0)
    assert cmd.closing_speed_mps == 0.0
    assert cmd.range_m == 1.000001e-9

    cmd = pn_intercept_guidance(origin, zero_vel, Vec3(1.0, 0.0, 0.0), zero_vel)
    assert cmd.velocity_cmd.x == 12.0
    assert cmd.accel_cmd.x == 10.0
    assert cmd.closing_speed_mps == 0.0
    assert cmd.range_m == 1.0


def test_pn_intercept_rejects_pursuer_speed_at_or_below_eps() -> None:
    target = Vec3(1.0, 0.0, 0.0)
    zero_vel = Vec3(0.0, 0.0, 0.0)
    origin = Vec3(0.0, 0.0, 0.0)

    cmd = pn_intercept_guidance(origin, zero_vel, target, zero_vel)
    assert cmd.velocity_cmd.x == 12.0
    assert cmd.accel_cmd.x == 10.0
    assert cmd.closing_speed_mps == 0.0

    with pytest.raises(ValueError, match="pursuer speed must exceed 1e-9"):
        pn_intercept_guidance(origin, Vec3(1e-9, 0.0, 0.0), target, zero_vel)

    cmd = pn_intercept_guidance(origin, Vec3(1.000001e-9, 0.0, 0.0), target, zero_vel)
    assert cmd.velocity_cmd.x == 12.0
    assert cmd.accel_cmd.x == 0.0
    assert cmd.closing_speed_mps == 1.000001e-9

    cmd = pn_intercept_guidance(origin, Vec3(1e-6, 0.0, 0.0), target, zero_vel)
    assert cmd.velocity_cmd.x == 12.0
    assert cmd.accel_cmd.x == 0.0
    assert cmd.closing_speed_mps == 1e-6


def test_pn_intercept_rejects_closing_speed_at_or_below_eps() -> None:
    pursuer_vel = Vec3(1.0, 0.0, 0.0)
    target_pos = Vec3(10.0, 0.0, 0.0)

    cmd = pn_intercept_guidance(Vec3(0.0, 0.0, 0.0), pursuer_vel, target_pos, Vec3(1.0, 0.0, 0.0))
    assert cmd.velocity_cmd.x == 12.0
    assert cmd.accel_cmd.x == 10.0
    assert cmd.closing_speed_mps == 0.0

    c_bad = 1.0000000272292196e-09
    with pytest.raises(ValueError, match="closing speed must exceed 1e-9"):
        pn_intercept_guidance(Vec3(0.0, 0.0, 0.0), pursuer_vel, target_pos, Vec3(1.0 - c_bad, 0.0, 0.0))

    c_ok = 1.0000000272292198e-09
    cmd = pn_intercept_guidance(Vec3(0.0, 0.0, 0.0), pursuer_vel, target_pos, Vec3(1.0 - c_ok, 0.0, 0.0))
    assert cmd.velocity_cmd.x == 12.0
    assert cmd.accel_cmd.x == 0.0
    assert cmd.closing_speed_mps == 1.000000082740371e-09

    cmd = pn_intercept_guidance(Vec3(0.0, 0.0, 0.0), pursuer_vel, target_pos, Vec3(1.0 - 1e-6, 0.0, 0.0))
    assert cmd.velocity_cmd.x == 12.0
    assert cmd.accel_cmd.x == 0.0
    assert cmd.closing_speed_mps == 1.0000000000287557e-06


def test_stopped_pursuer_on_collision_course_accelerates() -> None:
    cmd = pn_intercept_guidance(
        Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0),
        Vec3(100.0, 0.0, 0.0), Vec3(-5.0, 0.0, 0.0),
    )
    assert cmd.closing_speed_mps == pytest.approx(5.0)
    assert cmd.accel_cmd.x == pytest.approx(10.0)
    assert cmd.accel_cmd.y == pytest.approx(0.0, abs=1e-12)
    assert cmd.accel_cmd.z == pytest.approx(0.0, abs=1e-12)
    assert cmd.velocity_cmd.x == pytest.approx(12.0)


def test_l1_los_guidance_rejects_non_finite_lookahead() -> None:
    pos = Vec3(0.0, 5.0, 0.0)
    vel = Vec3(12.0, 0.0, 0.0)
    seg_start = Vec3(0.0, 0.0, 0.0)
    seg_end = Vec3(100.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="lookahead_distance_m must be positive"):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(lookahead_distance_m=math.nan))
    with pytest.raises(ValueError, match="lookahead_distance_m must be positive"):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(lookahead_distance_m=math.inf))
    with pytest.raises(ValueError, match="lookahead_distance_m must be positive"):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(lookahead_distance_m=0.0))
    with pytest.raises(ValueError, match="lookahead_distance_m must be positive"):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(lookahead_distance_m=-1.0))
    cmd = l1_los_guidance(pos, vel, seg_start, seg_end)
    assert cmd.accel_cmd == Vec3(0.0, -6.399999999999999, 0.0)
    assert cmd.cross_track_error_m == 5.0


def test_l1_los_guidance_rejects_non_finite_position() -> None:
    pos = Vec3(0.0, 5.0, 0.0)
    vel = Vec3(12.0, 0.0, 0.0)
    seg_start = Vec3(0.0, 0.0, 0.0)
    seg_end = Vec3(100.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="position, velocity, and segment endpoints must be finite"):
        l1_los_guidance(Vec3(math.nan, 0.0, 0.0), vel, seg_start, seg_end)
    with pytest.raises(ValueError, match="position, velocity, and segment endpoints must be finite"):
        l1_los_guidance(pos, Vec3(math.nan, 0.0, 0.0), seg_start, seg_end)
    with pytest.raises(ValueError, match="position, velocity, and segment endpoints must be finite"):
        l1_los_guidance(pos, vel, Vec3(math.nan, 0.0, 0.0), seg_end)
    with pytest.raises(ValueError, match="position, velocity, and segment endpoints must be finite"):
        l1_los_guidance(pos, vel, seg_start, Vec3(0.0, math.inf, 0.0))
    cmd = l1_los_guidance(pos, vel, seg_start, seg_end)
    assert cmd.arrived is False
    assert cmd.accel_cmd == Vec3(0.0, -6.399999999999999, 0.0)


def test_l1_los_guidance_rejects_non_finite_max_accel() -> None:
    pos = Vec3(0.0, 5.0, 0.0)
    vel = Vec3(12.0, 0.0, 0.0)
    seg_start = Vec3(0.0, 0.0, 0.0)
    seg_end = Vec3(100.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="max_accel_mps2 must be positive"):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(max_accel_mps2=math.nan))
    with pytest.raises(ValueError, match="max_accel_mps2 must be positive"):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(max_accel_mps2=math.inf))
    with pytest.raises(ValueError, match="max_accel_mps2 must be positive"):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(max_accel_mps2=0.0))
    with pytest.raises(ValueError, match="max_accel_mps2 must be positive"):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(max_accel_mps2=-1.0))
    cmd = l1_los_guidance(pos, vel, seg_start, seg_end)
    assert cmd.velocity_cmd == Vec3(11.31370849898476, -3.999999999999999, 0.0)
    assert cmd.accel_cmd == Vec3(0.0, -6.399999999999999, 0.0)


def test_l1_los_guidance_rejects_non_finite_cruise_speed() -> None:
    pos = Vec3(0.0, 5.0, 0.0)
    vel = Vec3(12.0, 0.0, 0.0)
    seg_start = Vec3(0.0, 0.0, 0.0)
    seg_end = Vec3(100.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="cruise_speed_mps must be positive"):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(cruise_speed_mps=math.nan))
    with pytest.raises(ValueError, match="cruise_speed_mps must be positive"):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(cruise_speed_mps=math.inf))
    with pytest.raises(ValueError, match="cruise_speed_mps must be positive"):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(cruise_speed_mps=0.0))
    with pytest.raises(ValueError, match="cruise_speed_mps must be positive"):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(cruise_speed_mps=-1.0))
    cmd = l1_los_guidance(pos, vel, seg_start, seg_end)
    assert cmd.velocity_cmd == Vec3(11.31370849898476, -3.999999999999999, 0.0)
    assert cmd.accel_cmd == Vec3(0.0, -6.399999999999999, 0.0)


def test_l1_los_guidance_rejects_non_finite_arrival_radius() -> None:
    pos = Vec3(100.0, 0.0, 0.0)
    vel = Vec3(12.0, 0.0, 0.0)
    seg_start = Vec3(0.0, 0.0, 0.0)
    seg_end = Vec3(100.0, 0.0, 0.0)
    msg = "arrival_radius_m must be non-negative"
    with pytest.raises(ValueError, match=msg):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(arrival_radius_m=math.nan))
    with pytest.raises(ValueError, match=msg):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(arrival_radius_m=math.inf))
    with pytest.raises(ValueError, match=msg):
        l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(arrival_radius_m=-1.0))
    zero = l1_los_guidance(pos, vel, seg_start, seg_end, LOSConfig(arrival_radius_m=0.0))
    assert zero.arrived is True
    assert zero.velocity_cmd == Vec3(0.0, 0.0, 0.0)
    assert zero.accel_cmd == Vec3(0.0, 0.0, 0.0)
    cmd = l1_los_guidance(pos, vel, seg_start, seg_end)
    assert cmd.arrived is True
    assert cmd.velocity_cmd == Vec3(0.0, 0.0, 0.0)
    assert cmd.accel_cmd == Vec3(0.0, 0.0, 0.0)


def test_pn_intercept_guidance_rejects_non_finite_nav_gain() -> None:
    pursuer = Vec3(0.0, 0.0, 0.0)
    pursuer_vel = Vec3(10.0, 0.0, 0.0)
    target = Vec3(100.0, 0.0, 0.0)
    target_vel = Vec3(0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="nav_gain must be positive"):
        pn_intercept_guidance(pursuer, pursuer_vel, target, target_vel, LOSConfig(nav_gain=math.nan))
    with pytest.raises(ValueError, match="nav_gain must be positive"):
        pn_intercept_guidance(pursuer, pursuer_vel, target, target_vel, LOSConfig(nav_gain=math.inf))
    with pytest.raises(ValueError, match="nav_gain must be positive"):
        pn_intercept_guidance(pursuer, pursuer_vel, target, target_vel, LOSConfig(nav_gain=0.0))
    with pytest.raises(ValueError, match="nav_gain must be positive"):
        pn_intercept_guidance(pursuer, pursuer_vel, target, target_vel, LOSConfig(nav_gain=-1.0))
    cmd = pn_intercept_guidance(pursuer, pursuer_vel, target, target_vel)
    assert cmd.closing_speed_mps == pytest.approx(10.0)
    assert cmd.range_m == pytest.approx(100.0)
    assert cmd.accel_cmd == Vec3(0.0, 0.0, 0.0)


def test_pn_intercept_guidance_rejects_non_finite_position() -> None:
    pursuer = Vec3(0.0, 0.0, 0.0)
    pursuer_vel = Vec3(10.0, 0.0, 0.0)
    target = Vec3(100.0, 0.0, 0.0)
    target_vel = Vec3(0.0, 0.0, 0.0)
    msg = "pursuer and target position and velocity must be finite"
    with pytest.raises(ValueError, match=msg):
        pn_intercept_guidance(pursuer, pursuer_vel, Vec3(math.nan, 0.0, 0.0), target_vel)
    with pytest.raises(ValueError, match=msg):
        pn_intercept_guidance(Vec3(math.nan, 0.0, 0.0), pursuer_vel, target, target_vel)
    with pytest.raises(ValueError, match=msg):
        pn_intercept_guidance(pursuer, Vec3(math.nan, 0.0, 0.0), target, target_vel)
    with pytest.raises(ValueError, match=msg):
        pn_intercept_guidance(pursuer, pursuer_vel, target, Vec3(0.0, math.inf, 0.0))
    cmd = pn_intercept_guidance(pursuer, pursuer_vel, target, target_vel)
    assert cmd.closing_speed_mps == pytest.approx(10.0)
    assert cmd.range_m == pytest.approx(100.0)
    assert cmd.accel_cmd == Vec3(0.0, 0.0, 0.0)


def test_pn_intercept_guidance_rejects_non_finite_cruise_speed() -> None:
    pursuer = Vec3(0.0, 0.0, 0.0)
    pursuer_vel = Vec3(10.0, 0.0, 0.0)
    target = Vec3(100.0, 0.0, 0.0)
    target_vel = Vec3(0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="cruise_speed_mps must be positive"):
        pn_intercept_guidance(
            pursuer, pursuer_vel, target, target_vel, LOSConfig(cruise_speed_mps=math.nan)
        )
    with pytest.raises(ValueError, match="cruise_speed_mps must be positive"):
        pn_intercept_guidance(
            pursuer, pursuer_vel, target, target_vel, LOSConfig(cruise_speed_mps=math.inf)
        )
    with pytest.raises(ValueError, match="cruise_speed_mps must be positive"):
        pn_intercept_guidance(
            pursuer, pursuer_vel, target, target_vel, LOSConfig(cruise_speed_mps=0.0)
        )
    with pytest.raises(ValueError, match="cruise_speed_mps must be positive"):
        pn_intercept_guidance(
            pursuer, pursuer_vel, target, target_vel, LOSConfig(cruise_speed_mps=-1.0)
        )
    cmd = pn_intercept_guidance(pursuer, pursuer_vel, target, target_vel)
    assert cmd.velocity_cmd == Vec3(12.0, 0.0, 0.0)
    assert cmd.accel_cmd == Vec3(0.0, 0.0, 0.0)
    assert cmd.closing_speed_mps == pytest.approx(10.0)


def test_pn_intercept_guidance_rejects_non_finite_max_accel() -> None:
    pursuer = Vec3(0.0, 0.0, 0.0)
    pursuer_vel = Vec3(10.0, 0.0, 0.0)
    target = Vec3(100.0, 20.0, 0.0)
    target_vel = Vec3(0.0, -5.0, 0.0)
    with pytest.raises(ValueError, match="max_accel_mps2 must be positive"):
        pn_intercept_guidance(
            pursuer, pursuer_vel, target, target_vel, LOSConfig(max_accel_mps2=math.nan)
        )
    with pytest.raises(ValueError, match="max_accel_mps2 must be positive"):
        pn_intercept_guidance(
            pursuer, pursuer_vel, target, target_vel, LOSConfig(max_accel_mps2=math.inf)
        )
    with pytest.raises(ValueError, match="max_accel_mps2 must be positive"):
        pn_intercept_guidance(
            pursuer, pursuer_vel, target, target_vel, LOSConfig(max_accel_mps2=0.0)
        )
    with pytest.raises(ValueError, match="max_accel_mps2 must be positive"):
        pn_intercept_guidance(
            pursuer, pursuer_vel, target, target_vel, LOSConfig(max_accel_mps2=-1.0)
        )
    cmd = pn_intercept_guidance(pursuer, pursuer_vel, target, target_vel)
    assert cmd.accel_cmd == Vec3(0.18306213017751483, -0.9153106508875741, 0.0)
    assert cmd.velocity_cmd == Vec3(11.951815256152043, -1.0742960871246163, 0.0)
    assert cmd.closing_speed_mps == pytest.approx(10.786387432600122)


def test_compute_l1_lookahead_rejects_non_finite() -> None:
    pos = Vec3(0.0, 1.0, 0.0)
    seg_start = Vec3(0.0, 0.0, 0.0)
    seg_end = Vec3(100.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="lookahead_m must be finite"):
        compute_l1_lookahead(pos, seg_start, seg_end, float("nan"))


def test_cross_track_error_rejects_non_finite_position() -> None:
    start = Vec3(0.0, 0.0, 0.0)
    end = Vec3(100.0, 0.0, 0.0)
    finite = compute_cross_track_error(Vec3(0.0, 1.0, 0.0), start, end)
    assert finite.error_m == pytest.approx(1.0)
    assert finite.closest_point == Vec3(0.0, 0.0, 0.0)
    assert finite.progress == pytest.approx(0.0)
    with pytest.raises(ValueError, match="position and segment endpoints must be finite"):
        compute_cross_track_error(Vec3(float("nan"), 1.0, 0.0), start, end)


def test_clamp_norm_rejects_non_finite_max_mag() -> None:
    assert _clamp_norm(Vec3(3, 0, 0), 2.0) == Vec3(2.0, 0.0, 0.0)
    assert _clamp_norm(Vec3(1, 0, 0), 2.0) == Vec3(1, 0, 0)
    with pytest.raises(ValueError, match="max_mag must be finite"):
        _clamp_norm(Vec3(3, 0, 0), float("nan"))


def test_l1_los_guidance_rejects_accel_norm_at_or_below_eps() -> None:
    seg_start = Vec3(0.0, 0.0, 0.0)
    seg_end = Vec3(10.0, 0.0, 0.0)
    pos = Vec3(0.0, 0.0, 0.0)
    base = dict(lookahead_distance_m=5.0, max_accel_mps2=1e-12, arrival_radius_m=0.0)

    def accel(cruise: float, vel: Vec3) -> Vec3:
        cfg = LOSConfig(cruise_speed_mps=cruise, **base)
        return l1_los_guidance(pos, vel, seg_start, seg_end, cfg).accel_cmd

    a = accel(1e-12, Vec3(0.0, 0.0, 0.0))
    assert a.x == pytest.approx(1e-12)
    assert a.y == pytest.approx(0.0)
    assert a.z == pytest.approx(0.0)

    a = accel(1e-8, Vec3(1e-8, 0.0, 0.0))
    assert a.x == pytest.approx(0.0)
    assert a.y == pytest.approx(0.0)
    assert a.z == pytest.approx(0.0)

    with pytest.raises(ValueError, match="acceleration norm must exceed 1e-9"):
        accel(1e-9, Vec3(0.0, 0.0, 0.0))

    a = accel(1.000001e-9, Vec3(0.0, 0.0, 0.0))
    assert a.x == pytest.approx(1e-12)
    assert a.y == pytest.approx(0.0)
    assert a.z == pytest.approx(0.0)

    a = accel(1e-8, Vec3(0.0, 0.0, 0.0))
    assert a.x == pytest.approx(1e-12)
    assert a.y == pytest.approx(0.0)
    assert a.z == pytest.approx(0.0)


def test_l1_los_guidance_rejects_speed_at_or_below_eps() -> None:
    cfg = LOSConfig(
        lookahead_distance_m=5.0,
        cruise_speed_mps=12.0,
        max_accel_mps2=10.0,
        arrival_radius_m=0.0,
    )
    seg_start = Vec3(0.0, 0.0, 0.0)
    seg_end = Vec3(10.0, 0.0, 0.0)
    pos = Vec3(0.0, 0.0, 0.0)

    cmd = l1_los_guidance(pos, Vec3(0.0, 0.0, 0.0), seg_start, seg_end, cfg)
    assert cmd.accel_cmd == Vec3(10.0, 0.0, 0.0)
    assert cmd.velocity_cmd.x == 12.0

    with pytest.raises(ValueError, match="speed must exceed 1e-9"):
        l1_los_guidance(pos, Vec3(1e-9, 0.0, 0.0), seg_start, seg_end, cfg)

    cmd = l1_los_guidance(pos, Vec3(1.000001e-9, 0.0, 0.0), seg_start, seg_end, cfg)
    assert cmd.accel_cmd == Vec3(0.0, 0.0, 0.0)
    assert cmd.velocity_cmd.x == 12.0

    cmd = l1_los_guidance(pos, Vec3(1e-6, 0.0, 0.0), seg_start, seg_end, cfg)
    assert cmd.accel_cmd == Vec3(0.0, 0.0, 0.0)
    assert cmd.velocity_cmd.x == 12.0


def test_l1_los_guidance_rejects_length_inside_floor() -> None:
    pos = Vec3(0.0, 0.0, 0.0)
    vel = Vec3(1.0, 0.0, 0.0)
    start = Vec3(0.0, 0.0, 0.0)
    end = Vec3(10.0, 0.0, 0.0)

    def guide(lookahead: float):
        return l1_los_guidance(
            pos, vel, start, end, LOSConfig(lookahead_distance_m=lookahead, arrival_radius_m=0.0)
        )

    wide = guide(1.0)
    assert wide.velocity_cmd == Vec3(12.0, 0.0, 0.0)
    assert wide.accel_cmd == Vec3(0.0, 0.0, 0.0)

    with pytest.raises(ValueError, match="line of sight length must exceed 1e-9"):
        guide(1e-9)

    nxt = guide(1.0000000000000003e-9)
    assert nxt.velocity_cmd == Vec3(12.0, 0.0, 0.0)
    assert nxt.accel_cmd == Vec3(0.0, 0.0, 0.0)

