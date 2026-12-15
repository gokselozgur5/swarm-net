"""Unit tests for AGL terrain-following radar and ridge clearance controller."""

import math

import pytest

from swarm_net.models import Vec3
from swarm_net.terrain import ElevationGrid
from swarm_net.terrain_following import (
    ClearanceAlert,
    ClearanceStatus,
    ElevationSample,
    LookaheadProfile,
    RadarReturn,
    TerrainFollowingConfig,
    TerrainFollowingController,
    compute_climb_rate_cmd,
    evaluate_clearance_guard,
    measure_agl_radar,
    sample_lookahead_profile,
    validate_terrain_following_config,
)


def test_config_validation_rejects_invalid_bounds() -> None:
    validate_terrain_following_config(TerrainFollowingConfig())
    with pytest.raises(ValueError):
        validate_terrain_following_config(TerrainFollowingConfig(min_agl_m=0.0))
    with pytest.raises(ValueError):
        validate_terrain_following_config(TerrainFollowingConfig(target_agl_m=10.0, min_agl_m=15.0))
    with pytest.raises(ValueError):
        validate_terrain_following_config(TerrainFollowingConfig(min_lookahead_m=50.0, max_lookahead_m=30.0))
    with pytest.raises(ValueError):
        validate_terrain_following_config(TerrainFollowingConfig(max_climb_rate_mps=-1.0))


def test_lookahead_horizon_is_sampled_when_step_does_not_divide() -> None:
    cfg = TerrainFollowingConfig(
        lookahead_time_s=1.0,
        min_lookahead_m=80.0,
        max_lookahead_m=80.0,
        sample_step_m=7.0,
    )
    prof = sample_lookahead_profile(
        lambda _x, _y: 0.0,
        Vec3(0.0, 0.0, 50.0),
        Vec3(0.0, 0.0, 0.0),
        cfg,
        heading_rad=0.0,
    )
    assert [s.distance_m for s in prof.samples] == pytest.approx(
        [0, 7, 14, 21, 28, 35, 42, 49, 56, 63, 70, 77, 80]
    )


def test_lookahead_profile_samples_grid_and_callable() -> None:
    cfg = TerrainFollowingConfig(lookahead_time_s=4.0, min_lookahead_m=20.0, max_lookahead_m=80.0, sample_step_m=10.0)
    grid = ElevationGrid(elevations=((10.0, 20.0, 40.0), (10.0, 20.0, 40.0)), cell_size=20.0)
    prof = sample_lookahead_profile(grid, Vec3(0.0, 0.0, 50.0), Vec3(10.0, 0.0, 0.0), cfg)
    assert prof.horizon_m == pytest.approx(40.0)
    assert prof.local_elevation_m == pytest.approx(10.0)
    assert prof.max_elevation_m == pytest.approx(40.0)
    assert prof.critical_distance_m == pytest.approx(40.0)
    assert prof.ridge_slope == pytest.approx(0.75)
    hover = sample_lookahead_profile(lambda x, y: 5.0 + 0.5 * y, Vec3(0.0, 0.0, 30.0), Vec3(0.0, 0.0, 0.0), cfg, heading_rad=math.pi / 2.0)
    assert hover.horizon_m == pytest.approx(20.0)
    assert hover.max_elevation_m == pytest.approx(15.0)


def test_radar_return_range_and_forward_ridge_detection() -> None:
    cfg = TerrainFollowingConfig(max_radar_range_m=50.0, lookahead_time_s=4.0, min_lookahead_m=40.0, sample_step_m=10.0)
    prof = sample_lookahead_profile(lambda x, _y: 30.0 if x >= 30.0 else 0.0, Vec3(0.0, 0.0, 40.0), Vec3(10.0, 0.0, 0.0), cfg)
    ret = measure_agl_radar(Vec3(0.0, 0.0, 40.0), prof, cfg)
    assert ret.in_range is True
    assert ret.agl_m == pytest.approx(40.0)
    assert ret.forward_ridge_dist_m == pytest.approx(30.0)
    assert ret.min_forward_clearance_m == pytest.approx(10.0)
    high = measure_agl_radar(Vec3(0.0, 0.0, 40.0), prof, cfg, radar_agl_m=75.0)
    assert high.in_range is False
    with pytest.raises(ValueError):
        measure_agl_radar(Vec3(0.0, 0.0, 40.0), prof, cfg, radar_agl_m=float("nan"))


def test_clearance_guard_alerts_and_climb_command() -> None:
    cfg = TerrainFollowingConfig(target_agl_m=25.0, min_agl_m=12.0, clearance_margin_m=4.0, max_climb_rate_mps=5.0)
    flat = sample_lookahead_profile(lambda _x, _y: 100.0, Vec3(0.0, 0.0, 125.0), Vec3(10.0, 0.0, 0.0), cfg)
    alert_ok = evaluate_clearance_guard(Vec3(0.0, 0.0, 125.0), flat, measure_agl_radar(Vec3(0.0, 0.0, 125.0), flat, cfg), cfg)
    assert alert_ok.status == ClearanceStatus.NOMINAL
    assert compute_climb_rate_cmd(Vec3(0.0, 0.0, 125.0), alert_ok, cfg) == pytest.approx(0.0)
    low_pos = Vec3(0.0, 0.0, 108.0)
    alert_breach = evaluate_clearance_guard(low_pos, flat, measure_agl_radar(low_pos, flat, cfg), cfg)
    assert alert_breach.status == ClearanceStatus.MIN_AGL_BREACH
    assert compute_climb_rate_cmd(low_pos, alert_breach, cfg) == pytest.approx(5.0)
    ridge_prof = sample_lookahead_profile(lambda x, _y: 100.0 + max(0.0, x - 10.0) * 1.0, Vec3(0.0, 0.0, 120.0), Vec3(10.0, 0.0, 0.0), cfg)
    alert_pull = evaluate_clearance_guard(Vec3(0.0, 0.0, 120.0), ridge_prof, measure_agl_radar(Vec3(0.0, 0.0, 120.0), ridge_prof, cfg), cfg)
    assert alert_pull.status == ClearanceStatus.RIDGE_PULL_UP
    assert compute_climb_rate_cmd(Vec3(0.0, 0.0, 120.0), alert_pull, cfg) >= 4.0


def test_closed_loop_ridge_clearance_and_breach_reset() -> None:
    cfg = TerrainFollowingConfig(target_agl_m=20.0, min_agl_m=10.0, lookahead_time_s=6.0, max_climb_rate_mps=6.0, kp_agl=1.0)
    ctrl = TerrainFollowingController(cfg)
    ridge = lambda x, _y: 45.0 * math.exp(-((x - 120.0) / 35.0) ** 2)
    pos = Vec3(0.0, 0.0, 20.0)
    vel = Vec3(10.0, 0.0, 0.0)
    min_agl = float("inf")
    max_z = pos.z
    for _ in range(120):
        cmd = ctrl.step(pos, vel, ridge)
        min_agl = min(min_agl, cmd.agl_m)
        pos = Vec3(pos.x + vel.x * 0.2, pos.y, pos.z + cmd.climb_rate_mps * 0.2)
        max_z = max(max_z, pos.z)
    assert min_agl >= cfg.min_agl_m
    assert max_z >= 60.0
    assert pos.z < 40.0
    breach_cmd = ctrl.step(Vec3(0.0, 0.0, 5.0), vel, ridge)
    assert breach_cmd.status == ClearanceStatus.MIN_AGL_BREACH
    assert ctrl.breach_count == 1
    ctrl.reset()
    assert ctrl.breach_count == 0
    with pytest.raises(ValueError):
        ctrl.step(Vec3(float("nan"), 0.0, 20.0), vel, ridge)


def test_non_finite_dem_elevations_are_rejected() -> None:
    cfg = TerrainFollowingConfig()
    ctrl = TerrainFollowingController(cfg)
    vel = Vec3(10.0, 0.0, 0.0)
    # All-NaN callable must not report NOMINAL.
    with pytest.raises(ValueError, match="finite"):
        ctrl.step(Vec3(0.0, 0.0, 103.0), vel, lambda _x, _y: float("nan"))
    # Grid with NaN in column 0 must not skip min-AGL breach silently.
    nan_grid = ElevationGrid(
        elevations=((float("nan"), 100.0, 100.0), (float("nan"), 100.0, 100.0)),
        cell_size=40.0,
    )
    with pytest.raises(ValueError, match="finite"):
        ctrl.step(Vec3(0.0, 0.0, 103.0), vel, nan_grid)
    # Known local terrain with NaN ahead must not report NOMINAL clear.
    with pytest.raises(ValueError, match="finite"):
        ctrl.step(Vec3(0.0, 0.0, 140.0), vel, lambda x, _y: 100.0 if x < 10.0 else float("nan"))
    # Infinite elevation must also be rejected.
    with pytest.raises(ValueError, match="finite"):
        sample_lookahead_profile(lambda _x, _y: float("inf"), Vec3(0.0, 0.0, 125.0), vel, cfg)


def test_non_finite_climb_envelope_is_rejected() -> None:
    pos = Vec3(0.0, 0.0, 100.0)
    alert = ClearanceAlert(ClearanceStatus.NOMINAL, 25.0, 0.0, 100.0, "ok")
    assert compute_climb_rate_cmd(pos, alert) == 0.0
    nan_alert = ClearanceAlert(ClearanceStatus.NOMINAL, 25.0, 0.0, float("nan"), "ok")
    with pytest.raises(ValueError):
        compute_climb_rate_cmd(pos, nan_alert)


def test_non_finite_required_climb_is_rejected() -> None:
    pos = Vec3(0.0, 0.0, 100.0)
    finite = ClearanceAlert(ClearanceStatus.RIDGE_PULL_UP, 20.0, 2.0, 100.0, "ridge")
    assert compute_climb_rate_cmd(pos, finite) == 2.0
    nan = ClearanceAlert(ClearanceStatus.RIDGE_PULL_UP, 20.0, float("nan"), 100.0, "ridge")
    with pytest.raises(ValueError):
        compute_climb_rate_cmd(pos, nan)


def test_non_finite_climb_altitude_is_rejected() -> None:
    alert = ClearanceAlert(ClearanceStatus.NOMINAL, 25.0, 0.0, 100.0, "ok")
    assert compute_climb_rate_cmd(Vec3(0.0, 0.0, 100.0), alert) == 0.0
    with pytest.raises(ValueError):
        compute_climb_rate_cmd(Vec3(0.0, 0.0, float("nan")), alert)


def test_non_finite_lookahead_speed_is_rejected() -> None:
    pos = Vec3(0.0, 0.0, 100.0)
    sample = ElevationSample(10.0, 10.0, 0.0, 100.0)
    radar = RadarReturn(40.0, True, 10.0, 100.0, 40.0)
    finite = LookaheadProfile((sample,), 10.0, 10.0, 0.0, 100.0, 10.0, 0.0)
    assert evaluate_clearance_guard(pos, finite, radar).status == ClearanceStatus.RIDGE_PULL_UP
    nan_speed = LookaheadProfile((sample,), 10.0, float("nan"), 0.0, 100.0, 10.0, 0.0)
    with pytest.raises(ValueError):
        evaluate_clearance_guard(pos, nan_speed, radar)


def test_non_finite_lookahead_elevation_is_rejected() -> None:
    pos = Vec3(0.0, 0.0, 100.0)
    radar = RadarReturn(40.0, True, 10.0, 100.0, 40.0)
    sample = ElevationSample(10.0, 10.0, 0.0, 100.0)
    finite = LookaheadProfile((sample,), 10.0, 10.0, 0.0, 100.0, 10.0, 0.0)
    assert evaluate_clearance_guard(pos, finite, radar).status == ClearanceStatus.RIDGE_PULL_UP
    nan_sample = ElevationSample(10.0, 10.0, 0.0, float("nan"))
    nan_elev = LookaheadProfile((nan_sample,), 10.0, 10.0, 0.0, 100.0, 10.0, 0.0)
    with pytest.raises(ValueError):
        evaluate_clearance_guard(pos, nan_elev, radar)


def test_non_finite_lookahead_distance_is_rejected() -> None:
    pos = Vec3(0.0, 0.0, 100.0)
    radar = RadarReturn(40.0, True, 10.0, 100.0, 40.0)
    sample = ElevationSample(10.0, 10.0, 0.0, 100.0)
    finite = LookaheadProfile((sample,), 10.0, 10.0, 0.0, 100.0, 10.0, 0.0)
    assert evaluate_clearance_guard(pos, finite, radar).status == ClearanceStatus.RIDGE_PULL_UP
    nan_sample = ElevationSample(float("nan"), 10.0, 0.0, 100.0)
    nan_dist = LookaheadProfile((nan_sample,), 10.0, 10.0, 0.0, 100.0, 10.0, 0.0)
    with pytest.raises(ValueError):
        evaluate_clearance_guard(pos, nan_dist, radar)


def test_non_finite_clearance_altitude_is_rejected() -> None:
    sample = ElevationSample(10.0, 10.0, 0.0, 100.0)
    profile = LookaheadProfile((sample,), 10.0, 10.0, 0.0, 100.0, 10.0, 0.0)
    radar = RadarReturn(40.0, True, 10.0, 100.0, 40.0)
    finite = evaluate_clearance_guard(Vec3(0.0, 0.0, 100.0), profile, radar)
    assert finite.status == ClearanceStatus.RIDGE_PULL_UP
    with pytest.raises(ValueError):
        evaluate_clearance_guard(Vec3(0.0, 0.0, float("nan")), profile, radar)


def test_non_finite_config_values_are_rejected() -> None:
    with pytest.raises(ValueError, match="finite"):
        TerrainFollowingController(TerrainFollowingConfig(target_agl_m=float("nan")))
    with pytest.raises(ValueError, match="finite"):
        TerrainFollowingController(TerrainFollowingConfig(max_climb_rate_mps=float("inf")))


def test_non_finite_lookahead_velocity_is_rejected() -> None:
    src = lambda _x, _y: 0.0
    pos = Vec3(0.0, 0.0, 100.0)
    stopped = sample_lookahead_profile(src, pos, Vec3(0.0, 0.0, 0.0))
    assert stopped.horizon_m == pytest.approx(20.0)
    moving = sample_lookahead_profile(src, pos, Vec3(10.0, 0.0, 0.0))
    assert moving.horizon_m == pytest.approx(60.0)
    with pytest.raises(ValueError):
        sample_lookahead_profile(src, pos, Vec3(float("nan"), 0.0, 0.0))


def test_non_finite_lookahead_heading_is_rejected() -> None:
    src = lambda _x, _y: 0.0
    pos = Vec3(0.0, 0.0, 100.0)
    stopped = sample_lookahead_profile(src, pos, Vec3(0.0, 0.0, 0.0), heading_rad=0.0)
    assert stopped.horizon_m == pytest.approx(20.0)
    assert stopped.samples[1].x == pytest.approx(5.0)
    assert stopped.samples[1].y == pytest.approx(0.0)
    quarter = sample_lookahead_profile(src, pos, Vec3(0.0, 0.0, 0.0), heading_rad=math.pi / 2.0)
    assert quarter.samples[1].x == pytest.approx(0.0)
    assert quarter.samples[1].y == pytest.approx(5.0)
    with pytest.raises(ValueError):
        sample_lookahead_profile(src, pos, Vec3(0.0, 0.0, 0.0), heading_rad=float("nan"))


def test_non_finite_lookahead_position_is_rejected() -> None:
    src = lambda _x, _y: 0.0
    stopped = sample_lookahead_profile(src, Vec3(0.0, 0.0, 100.0), Vec3(0.0, 0.0, 0.0))
    assert stopped.samples[0].x == 0.0
    with pytest.raises(ValueError):
        sample_lookahead_profile(src, Vec3(float("nan"), 0.0, 100.0), Vec3(0.0, 0.0, 0.0))


def test_sample_lookahead_profile_drops_extra_sample_past_integer() -> None:
    """Do not ceil horizon/sample_step when ratio is one ULP above an integer."""
    pos = Vec3(0.0, 0.0, 10.0)
    vel = Vec3(1.0, 0.0, 0.0)
    h_sum = 0.1 + 0.1 + 0.1
    step = 0.1
    cfg_sum = TerrainFollowingConfig(
        min_lookahead_m=h_sum,
        max_lookahead_m=h_sum,
        sample_step_m=step,
        lookahead_time_s=1.0,
        min_agl_m=1.0,
        target_agl_m=2.0,
    )
    prof_sum = sample_lookahead_profile(lambda x, y: 0.0, pos, vel, cfg_sum)
    assert len(prof_sum.samples) == 4
    assert [s.distance_m for s in prof_sum.samples] == [0.0, 0.1, 0.2, h_sum]

    h = 0.3
    cfg_01 = TerrainFollowingConfig(
        min_lookahead_m=h,
        max_lookahead_m=h,
        sample_step_m=0.1,
        lookahead_time_s=1.0,
        min_agl_m=1.0,
        target_agl_m=2.0,
    )
    prof_01 = sample_lookahead_profile(lambda x, y: 0.0, pos, vel, cfg_01)
    assert len(prof_01.samples) == 4
    assert [s.distance_m for s in prof_01.samples] == [0.0, 0.1, 0.2, 0.3]

    cfg_03 = TerrainFollowingConfig(
        min_lookahead_m=h,
        max_lookahead_m=h,
        sample_step_m=0.3,
        lookahead_time_s=1.0,
        min_agl_m=1.0,
        target_agl_m=2.0,
    )
    prof_03 = sample_lookahead_profile(lambda x, y: 0.0, pos, vel, cfg_03)
    assert len(prof_03.samples) == 2
    assert [s.distance_m for s in prof_03.samples] == [0.0, 0.3]


def test_sample_lookahead_rejects_ridge_distance_at_or_below_one_micrometer() -> None:
    """Ridge slope at exactly 1e-6 m must raise instead of reporting zero slope."""
    pos = Vec3(0.0, 0.0, 10.0)
    vel = Vec3(0.0, 0.0, 0.0)
    h = 1e-6
    cfg_flat = TerrainFollowingConfig(min_lookahead_m=h, max_lookahead_m=h, sample_step_m=h)
    flat = sample_lookahead_profile(lambda x, _y: 0.0, pos, vel, cfg_flat, heading_rad=0.0)
    assert flat.ground_speed_mps == 0.0
    assert flat.critical_distance_m == 0.0
    assert flat.ridge_slope == 0.0
    cfg_ridge = TerrainFollowingConfig(min_lookahead_m=h, max_lookahead_m=h, sample_step_m=h)
    with pytest.raises(ValueError, match="critical distance must exceed 1e-6"):
        sample_lookahead_profile(lambda x, _y: x, pos, vel, cfg_ridge, heading_rad=0.0)
    h_ok = 1.000001e-6
    cfg_ok = TerrainFollowingConfig(min_lookahead_m=h_ok, max_lookahead_m=h_ok, sample_step_m=h_ok)
    prof_ok = sample_lookahead_profile(lambda x, _y: x, pos, vel, cfg_ok, heading_rad=0.0)
    assert prof_ok.ground_speed_mps == 0.0
    assert prof_ok.critical_distance_m == h_ok
    assert prof_ok.ridge_slope == 1.0
    h_step = 1e-5
    cfg_step = TerrainFollowingConfig(min_lookahead_m=h_step, max_lookahead_m=h_step, sample_step_m=h_step)
    prof_step = sample_lookahead_profile(lambda x, _y: x, pos, vel, cfg_step, heading_rad=0.0)
    assert prof_step.ground_speed_mps == 0.0
    assert prof_step.critical_distance_m == h_step
    assert prof_step.ridge_slope == 1.0


def test_sample_lookahead_rejects_ground_speed_at_or_below_one_micrometer() -> None:
    """Ground speed in (0, 1e-6] must raise; zero and above-boundary cases stay distinct."""

    def elev(x: float, _y: float) -> float:
        return float(x)

    cfg = TerrainFollowingConfig()
    pos = Vec3(0.0, 0.0, 10.0)
    heading = 0.0

    prof_zero = sample_lookahead_profile(
        elev, pos, Vec3(0.0, 0.0, 0.0), cfg, heading_rad=heading
    )
    assert prof_zero.ground_speed_mps == 0.0
    assert prof_zero.ridge_slope == 1.0
    assert prof_zero.critical_distance_m == 20.0
    assert prof_zero.horizon_m == 20.0
    assert prof_zero.max_elevation_m == 20.0

    with pytest.raises(ValueError, match="ground speed must exceed 1e-6"):
        sample_lookahead_profile(
            elev, pos, Vec3(0.0, 1e-6, 0.0), cfg, heading_rad=heading
        )

    s_above = 1.000001e-6
    prof_above = sample_lookahead_profile(
        elev, pos, Vec3(0.0, s_above, 0.0), cfg, heading_rad=heading
    )
    assert prof_above.ground_speed_mps == s_above
    assert prof_above.ridge_slope == 0.0
    assert prof_above.critical_distance_m == 0.0
    assert prof_above.horizon_m == 20.0
    assert prof_above.max_elevation_m == 0.0

    s_fast = 1e-5
    prof_fast = sample_lookahead_profile(
        elev, pos, Vec3(0.0, s_fast, 0.0), cfg, heading_rad=heading
    )
    assert prof_fast.ground_speed_mps == s_fast
    assert prof_fast.ridge_slope == 0.0
    assert prof_fast.critical_distance_m == 0.0
    assert prof_fast.horizon_m == 20.0
    assert prof_fast.max_elevation_m == 0.0


def test_evaluate_clearance_rejects_ground_speed_at_or_below_one_micrometer() -> None:
    """Profile ground speed in (0, 1e-6] must raise; zero and above-boundary climbs differ."""
    pos = Vec3(0.0, 0.0, 0.0)
    radar = RadarReturn(30.0, True, 10.0, 100.0, 30.0)
    sample = ElevationSample(10.0, 10.0, 0.0, 100.0)

    def profile_for(speed: float) -> LookaheadProfile:
        return LookaheadProfile((sample,), 10.0, speed, 0.0, 100.0, 10.0, 10.0)

    alert_zero = evaluate_clearance_guard(pos, profile_for(0.0), radar)
    assert alert_zero.status == ClearanceStatus.NOMINAL
    assert alert_zero.required_climb_mps == 0.0
    assert alert_zero.reason == "clear"

    with pytest.raises(ValueError, match="ground speed must exceed 1e-6"):
        evaluate_clearance_guard(pos, profile_for(1e-6), radar)

    alert_above = evaluate_clearance_guard(pos, profile_for(1.000001e-6), radar)
    assert alert_above.status == ClearanceStatus.CLIMB_ADVISORY
    assert alert_above.required_climb_mps == 1.1600011599999999e-05
    assert alert_above.reason == "rising_terrain"

    alert_fast = evaluate_clearance_guard(pos, profile_for(1e-5), radar)
    assert alert_fast.status == ClearanceStatus.CLIMB_ADVISORY
    assert alert_fast.required_climb_mps == 0.00011600000000000001
    assert alert_fast.reason == "rising_terrain"
