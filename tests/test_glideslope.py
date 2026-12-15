"""Unit tests for precision approach and flare glideslope controller."""

import math

import pytest

from swarm_net.glideslope import (
    ApproachCorridor,
    ApproachPhase,
    GlideslopeConfig,
    GlideslopeController,
    GlideslopeError,
    GoAroundStatus,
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
    assert err.lateral_error_m == pytest.approx(-2.0)
    assert err.vertical_error_m == pytest.approx(1.5)
    assert err.glide_angle_error_deg > 0.0
    north = ApproachCorridor(touchdown=Vec3(0.0, 0.0, 0.0), approach_heading_rad=math.pi / 2.0)
    err_n = compute_glideslope_error(Vec3(-3.0, -40.0, 4.0), north, cfg)
    assert err_n.along_track_m == pytest.approx(40.0)
    assert err_n.lateral_error_m == pytest.approx(-3.0)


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


def _approach_error(vertical_error_m: float) -> GlideslopeError:
    return GlideslopeError(0.0, 0.0, vertical_error_m, 0.0, 10.0, 0.0, 100.0)


def _lateral_error(lateral_error_m: float) -> GlideslopeError:
    return GlideslopeError(0.0, lateral_error_m, 0.0, 0.0, 10.0, 0.0, 100.0)


def _along_error(along_track_m: float) -> GlideslopeError:
    return GlideslopeError(along_track_m, 0.0, 0.0, 0.0, 10.0, 0.0, 100.0)


def _height_error(height_above_touchdown_m: float) -> GlideslopeError:
    return GlideslopeError(-5.0, 0.0, 0.0, 0.0, height_above_touchdown_m, 0.0, 100.0)


def test_descent_rate_rejects_non_finite_vertical_error() -> None:
    cfg = GlideslopeConfig()
    assert compute_descent_rate_cmd(_approach_error(0.0), cfg) == -1.0510423526567647
    assert compute_descent_rate_cmd(_approach_error(2.0), cfg) == -2.6510423526567646
    with pytest.raises(ValueError, match="vertical_error_m must be finite"):
        compute_descent_rate_cmd(_approach_error(float("nan")), cfg, None)


def test_go_around_rejects_non_finite_vertical_error() -> None:
    cfg = GlideslopeConfig()
    vel = Vec3(0.0, 0.0, 0.0)
    assert evaluate_go_around(_approach_error(0.0), vel, False, cfg) == GoAroundStatus(False, None)
    high = evaluate_go_around(_approach_error(6.0), vel, False, cfg)
    assert high == GoAroundStatus(True, "vertical_error")
    low = evaluate_go_around(_approach_error(-6.0), vel, False, cfg)
    assert low == GoAroundStatus(True, "vertical_error")
    with pytest.raises(ValueError, match="vertical_error_m must be finite"):
        evaluate_go_around(_approach_error(float("nan")), vel, False, cfg)


def test_go_around_rejects_non_finite_lateral_error() -> None:
    cfg = GlideslopeConfig()
    vel = Vec3(0.0, 0.0, 0.0)
    clear = evaluate_go_around(_lateral_error(0.0), vel, False, cfg)
    assert clear == GoAroundStatus(False, None)
    triggered = evaluate_go_around(_lateral_error(5.0), vel, False, cfg)
    assert triggered == GoAroundStatus(True, "lateral_error")
    with pytest.raises(ValueError, match="lateral_error_m must be finite"):
        evaluate_go_around(_lateral_error(float("nan")), vel, False, cfg)


def test_go_around_rejects_non_finite_along_track_error() -> None:
    cfg = GlideslopeConfig()
    vel = Vec3(0.0, 0.0, 0.0)
    clear = evaluate_go_around(_along_error(0.0), vel, False, cfg)
    assert clear == GoAroundStatus(False, None)
    triggered = evaluate_go_around(_along_error(-5.0), vel, False, cfg)
    assert triggered == GoAroundStatus(True, "overshoot")
    with pytest.raises(ValueError, match="along_track_m must be finite"):
        evaluate_go_around(_along_error(float("nan")), vel, False, cfg)


def test_go_around_rejects_non_finite_height_above_touchdown() -> None:
    cfg = GlideslopeConfig()
    vel = Vec3(0.0, 0.0, 0.0)
    clear = evaluate_go_around(_height_error(0.0), vel, False, cfg)
    assert clear == GoAroundStatus(False, None)
    triggered = evaluate_go_around(_height_error(10.0), vel, False, cfg)
    assert triggered == GoAroundStatus(True, "overshoot")
    with pytest.raises(ValueError, match="height_above_touchdown_m must be finite"):
        evaluate_go_around(_height_error(float("nan")), vel, False, cfg)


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


def test_go_around_triggers_latch_and_reset() -> None:
    cfg = GlideslopeConfig(max_vertical_error_m=3.0, max_lateral_error_m=2.5, max_sink_rate_mps=4.0, go_around_climb_mps=2.5)
    corridor = ApproachCorridor(Vec3(0.0, 0.0, 0.0), 0.0)
    ctrl = GlideslopeController(corridor, cfg)
    err_lat = compute_glideslope_error(Vec3(-40.0, 3.0, 4.2), corridor, cfg)
    assert evaluate_go_around(err_lat, Vec3(10.0, 0.0, -1.0), False, cfg).reason == "lateral_error"
    err_ok = compute_glideslope_error(Vec3(-40.0, 0.0, 40.0 * math.tan(math.radians(6.0))), corridor, cfg)
    assert evaluate_go_around(err_ok, Vec3(10.0, 0.0, -4.5), False, cfg).reason == "excessive_sink_rate"
    ga_cmd = ctrl.step(Vec3(-40.0, 3.0, 4.2), Vec3(10.0, 0.0, -1.0))
    assert ga_cmd.phase == ApproachPhase.GO_AROUND
    assert ga_cmd.velocity_cmd.z == pytest.approx(2.5)
    still_ga = ctrl.step(Vec3(-30.0, 0.0, 3.0), Vec3(10.0, 0.0, 2.5))
    assert still_ga.phase == ApproachPhase.GO_AROUND
    ctrl.reset()
    recovered = ctrl.step(Vec3(-30.0, 0.0, 30.0 * math.tan(math.radians(6.0))), Vec3(10.0, 0.0, -1.0))
    assert recovered.phase == ApproachPhase.APPROACH


def test_closed_loop_approach_flare_and_touchdown() -> None:
    cfg = GlideslopeConfig(glideslope_deg=6.0, approach_speed_mps=8.0, flare_altitude_m=2.5, touchdown_altitude_m=0.15)
    ctrl = GlideslopeController(ApproachCorridor(Vec3(0.0, 0.0, 0.0), 0.0), cfg)
    pos = Vec3(-60.0, 1.5, 60.0 * math.tan(math.radians(6.0)) + 0.5)
    vel = Vec3(8.0, 0.0, -0.8)
    phases: set[ApproachPhase] = set()
    dt = 0.05
    for _ in range(240):
        cmd = ctrl.step(pos, vel)
        phases.add(cmd.phase)
        if cmd.phase == ApproachPhase.TOUCHDOWN:
            break
        vel = cmd.velocity_cmd
        pos = Vec3(pos.x + vel.x * dt, pos.y + vel.y * dt, pos.z + vel.z * dt)
    assert ApproachPhase.APPROACH in phases
    assert ApproachPhase.FLARE in phases
    assert ApproachPhase.TOUCHDOWN in phases
    assert abs(pos.y) < 0.1


def test_lateral_error_sign_matches_rust_cross_track_convention() -> None:
    """Lateral error is positive to the right of the inbound course (matching Rust)."""
    cfg = GlideslopeConfig(glideslope_deg=5.0)
    corridor = ApproachCorridor(touchdown=Vec3(0.0, 0.0, 0.0), approach_heading_rad=0.0)
    on_beam_z = 100.0 * math.tan(math.radians(5.0))
    err = compute_glideslope_error(Vec3(-100.0, -3.0, on_beam_z + 4.0), corridor, cfg)
    assert err.along_track_m == pytest.approx(100.0)
    assert err.vertical_error_m == pytest.approx(4.0)
    assert err.lateral_error_m == pytest.approx(3.0)


def test_go_around_triggers_when_low_and_far_out_within_flare_height() -> None:
    """Too-low glide path error triggers go-around even within flare altitude."""
    cfg = GlideslopeConfig()
    corridor = ApproachCorridor(Vec3(0.0, 0.0, 0.0), 0.0)
    pos = Vec3(-200.0, 0.0, 2.5)
    vel = Vec3(10.0, 0.0, -1.0)
    err = compute_glideslope_error(pos, corridor, cfg)
    status = evaluate_go_around(err, vel, in_flare=True, cfg=cfg)
    assert status.triggered is True
    assert status.reason == "vertical_error"
    cmd = GlideslopeController(corridor, cfg).step(pos, vel)
    assert cmd.phase == ApproachPhase.GO_AROUND
    assert cmd.go_around.triggered is True
    assert cmd.go_around.reason == "vertical_error"


def test_glideslope_rejects_non_finite_config_and_flare_height() -> None:
    """Non-finite config fields and flare height must raise ValueError."""
    import math
    import pytest

    from swarm_net.glideslope import compute_flare_profile, validate_glideslope_config

    for bad in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError):
            validate_glideslope_config(GlideslopeConfig(approach_speed_mps=bad))
        with pytest.raises(ValueError):
            validate_glideslope_config(GlideslopeConfig(kp_vertical=bad))
        with pytest.raises(ValueError):
            compute_flare_profile(bad)


def test_reject_flare_denominator_at_or_below_1e_9() -> None:
    """Exponential flare blend requires denom above 1e-9; tiny flare altitudes must fail."""
    flare_bad = 6e-10
    cfg_bad = GlideslopeConfig(flare_altitude_m=flare_bad, touchdown_altitude_m=0.0)
    with pytest.raises(ValueError, match="flare denominator must exceed 1e-9"):
        compute_flare_profile(flare_bad / 2.0, cfg_bad)

    flare_ok = 6.000001e-10
    cfg_ok = GlideslopeConfig(flare_altitude_m=flare_ok, touchdown_altitude_m=0.0)
    mid_ok = compute_flare_profile(flare_ok / 2.0, cfg_ok)
    assert mid_ok.target_altitude_m == 3.000000166933102e-10
    assert mid_ok.target_sink_mps == 0.7255211401882788
    assert mid_ok.flare_progress == 0.5

    flare_large = 1e-6
    cfg_large = GlideslopeConfig(flare_altitude_m=flare_large, touchdown_altitude_m=0.0)
    mid_large = compute_flare_profile(flare_large / 2.0, cfg_large)
    assert mid_large.target_altitude_m == 5.000002083002174e-07
    assert mid_large.target_sink_mps == 0.725521311940646
    assert mid_large.flare_progress == 0.5
