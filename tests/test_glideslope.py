"""Unit tests for precision approach and flare glideslope controller."""

import math

import pytest

from swarm_net.glideslope import (
    ApproachCorridor,
    ApproachPhase,
    GlideslopeConfig,
    GlideslopeController,
    compute_descent_rate_cmd,
    compute_flare_profile,
    compute_glideslope_error,
    evaluate_go_around,
    validate_glideslope_config,
)
from swarm_net.models import Vec3


def test_config_validation_rejects_invalid_bounds() -> None:
    validate_glideslope_config(GlideslopeConfig())
    with pytest.raises(ValueError):
        validate_glideslope_config(GlideslopeConfig(glideslope_deg=0.0))
    with pytest.raises(ValueError):
        validate_glideslope_config(GlideslopeConfig(touchdown_sink_mps=5.0, max_descent_rate_mps=4.0))
    with pytest.raises(ValueError):
        validate_glideslope_config(GlideslopeConfig(touchdown_altitude_m=3.5, flare_altitude_m=3.0))


def test_glideslope_error_on_path_offset_and_rotated_heading() -> None:
    cfg = GlideslopeConfig(glideslope_deg=6.0)
    corridor = ApproachCorridor(touchdown=Vec3(100.0, 0.0, 0.0), approach_heading_rad=0.0)
    nom_h = 50.0 * math.tan(math.radians(6.0))
    err = compute_glideslope_error(Vec3(50.0, 2.0, nom_h + 1.5), corridor, cfg)
    assert err.along_track_m == pytest.approx(50.0)
    assert err.lateral_error_m == pytest.approx(2.0)
    assert err.vertical_error_m == pytest.approx(1.5)
    assert err.glide_angle_error_deg > 0.0
    north = ApproachCorridor(touchdown=Vec3(0.0, 0.0, 0.0), approach_heading_rad=math.pi / 2.0)
    err_n = compute_glideslope_error(Vec3(-3.0, -40.0, 4.0), north, cfg)
    assert err_n.along_track_m == pytest.approx(40.0)
    assert err_n.lateral_error_m == pytest.approx(3.0)


def test_descent_rate_command_tracks_vertical_error_and_clamps() -> None:
    cfg = GlideslopeConfig(glideslope_deg=6.0, approach_speed_mps=10.0, kp_vertical=1.0, max_descent_rate_mps=3.0)
    corridor = ApproachCorridor(Vec3(0.0, 0.0, 0.0), 0.0)
    nom_h = 50.0 * math.tan(math.radians(6.0))
    nom_sink = 10.0 * math.tan(math.radians(6.0))
    on_path = compute_glideslope_error(Vec3(-50.0, 0.0, nom_h), corridor, cfg)
    assert compute_descent_rate_cmd(on_path, cfg) == pytest.approx(-nom_sink)
    too_high = compute_glideslope_error(Vec3(-50.0, 0.0, nom_h + 10.0), corridor, cfg)
    assert compute_descent_rate_cmd(too_high, cfg) == pytest.approx(-3.0)
    too_low = compute_glideslope_error(Vec3(-50.0, 0.0, nom_h - 3.0), corridor, cfg)
    assert compute_descent_rate_cmd(too_low, cfg) > -nom_sink


def test_exponential_flare_profile_transitions_smoothly_to_touchdown() -> None:
    cfg = GlideslopeConfig(glideslope_deg=6.0, approach_speed_mps=10.0, flare_altitude_m=3.0, touchdown_sink_mps=0.4)
    entry = compute_flare_profile(3.0, cfg)
    mid = compute_flare_profile(1.5, cfg)
    ground = compute_flare_profile(0.0, cfg)
    nom_sink = 10.0 * math.tan(math.radians(6.0))
    assert entry.target_sink_mps == pytest.approx(nom_sink)
    assert entry.flare_progress == pytest.approx(0.0)
    assert ground.target_sink_mps == pytest.approx(0.4)
    assert ground.flare_progress == pytest.approx(1.0)
    assert ground.target_sink_mps < mid.target_sink_mps < entry.target_sink_mps
