"""Unit tests for AGL terrain-following radar and ridge clearance controller."""

import math

import pytest

from swarm_net.models import Vec3
from swarm_net.terrain import ElevationGrid
from swarm_net.terrain_following import (
    ClearanceStatus,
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
