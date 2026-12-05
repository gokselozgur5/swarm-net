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
