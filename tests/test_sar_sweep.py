"""Unit tests for adaptive SAR sweep planning with wind drift and POD coverage."""

import math
import pytest

from swarm_net.models import Vec3
from swarm_net.sar_sweep import (
    DetectionModel,
    SweepMode,
    SweepSpec,
    WindDrift,
    advance_datum,
    compute_pod,
    cumulative_pod,
    plan_adaptive_expanding_square,
    plan_parallel_track,
    plan_sar_sweep,
    replan_remaining_sweep,
    required_track_spacing,
    resolve_track_spacing,
    select_sweep_mode,
    solve_wind_triangle,
    _compile_sweep_plan,
)


def test_spec_and_drift_validation() -> None:
    with pytest.raises(ValueError):
        SweepSpec(Vec3(0.0, 0.0, 0.0), area_width_m=0.0, area_height_m=50.0, sweep_width_m=20.0, airspeed_mps=15.0)
    with pytest.raises(ValueError):
        SweepSpec(Vec3(0.0, 0.0, 0.0), 100.0, 100.0, 20.0, 15.0, overlap_ratio=0.95)
    with pytest.raises(ValueError):
        SweepSpec(Vec3(0.0, 0.0, 0.0), 100.0, 100.0, 20.0, 15.0, target_pod=1.0)
    with pytest.raises(ValueError):
        WindDrift(datum_elapsed_s=-1.0)


def test_pod_models_and_adaptive_spacing() -> None:
    assert compute_pod(1.0, DetectionModel.DEFINITE) == pytest.approx(1.0)
    assert compute_pod(1.0, DetectionModel.RANDOM) == pytest.approx(1.0 - math.exp(-1.0))
    iamsar_c1 = compute_pod(1.0, DetectionModel.IAMSAR)
    assert 0.78 < iamsar_c1 < 0.80
    for model in DetectionModel:
        spacing = required_track_spacing(40.0, 0.85, model)
        assert compute_pod(40.0 / spacing, model) == pytest.approx(0.85, rel=1e-6)
    assert cumulative_pod([0.5, 0.5]) == pytest.approx(0.75)
    spec = SweepSpec(Vec3(0.0, 0.0, 0.0), 200.0, 200.0, 40.0, 15.0, overlap_ratio=0.2)
    assert resolve_track_spacing(spec) == pytest.approx(32.0)


def test_wind_triangle_and_limits() -> None:
    gs, hdg, crab = solve_wind_triangle(0.0, airspeed_mps=20.0, wind_x_mps=5.0, wind_y_mps=0.0)
    assert gs == pytest.approx(25.0)
    assert hdg == pytest.approx(0.0)
    assert crab == pytest.approx(0.0)

    gs_c, hdg_c, crab_c = solve_wind_triangle(0.0, airspeed_mps=20.0, wind_x_mps=0.0, wind_y_mps=-10.0)
    assert gs_c == pytest.approx(math.sqrt(300.0))
    assert crab_c == pytest.approx(math.asin(0.5))
    assert 20.0 * math.sin(hdg_c) - 10.0 == pytest.approx(0.0, abs=1e-9)

    with pytest.raises(ValueError, match="crosswind"):
        solve_wind_triangle(0.0, airspeed_mps=10.0, wind_x_mps=0.0, wind_y_mps=10.0)
    with pytest.raises(ValueError, match="headwind"):
        solve_wind_triangle(0.0, airspeed_mps=10.0, wind_x_mps=-10.0, wind_y_mps=0.0)


def test_zero_wind_keeps_track_heading() -> None:
    assert solve_wind_triangle(0.1, 20.0, 0.0, 0.0) == (20.0, 0.1, 0.0)
    assert solve_wind_triangle(-0.1, 20.0, 0.0, 0.0) == (20.0, -0.1, 0.0)
    assert solve_wind_triangle(0.0, 20.0, 5.0, 0.0)[0] == 25.0


def test_tiny_positive_groundspeed_is_accepted() -> None:
    gs, hdg, crab = solve_wind_triangle(0.0, 10.0, -10.0 + 5e-7, 0.0)
    assert 0.0 < gs < 1e-6
    assert hdg == pytest.approx(0.0, abs=1e-12)
    assert crab == pytest.approx(0.0, abs=1e-12)


def test_datum_drift_advance() -> None:
    drift = WindDrift(target_drift_x_mps=1.5, target_drift_y_mps=-0.5, datum_elapsed_s=20.0)
    shifted = advance_datum(Vec3(10.0, 20.0, 50.0), drift)
    assert shifted == Vec3(40.0, 10.0, 50.0)


def test_expanding_square_wind_and_pod() -> None:
    spec = SweepSpec(
        datum=Vec3(0.0, 0.0, 60.0),
        area_width_m=120.0,
        area_height_m=120.0,
        sweep_width_m=40.0,
        airspeed_mps=20.0,
        altitude_m=60.0,
        target_pod=0.90,
        heading_rad=math.pi / 4.0,
        initial_turn_sign=-1,
    )
    drift = WindDrift(wind_x_mps=4.0, wind_y_mps=2.0, target_drift_x_mps=0.5, datum_elapsed_s=40.0)
    plan = plan_adaptive_expanding_square(spec, drift=drift)
    assert plan.mode is SweepMode.EXPANDING_SQUARE
    assert plan.shifted_datum == Vec3(20.0, 0.0, 60.0)
    assert plan.waypoints[0].position == plan.shifted_datum
    assert plan.metrics.pod == pytest.approx(0.90, rel=1e-5)
    assert plan.metrics.total_time_s > plan.metrics.total_distance_m / 24.0
    assert any(abs(leg.crab_angle_rad) > 0.0 for leg in plan.legs)

    live_plan = plan_adaptive_expanding_square(spec, drift=drift, compensate_live_drift=True)
    assert live_plan.waypoints[-1].position.x > plan.waypoints[-1].position.x


def test_parallel_track_coverage_and_rotation() -> None:
    spec = SweepSpec(
        datum=Vec3(100.0, 50.0, 80.0),
        area_width_m=200.0,
        area_height_m=100.0,
        sweep_width_m=50.0,
        airspeed_mps=25.0,
        altitude_m=80.0,
        target_pod=0.85,
        heading_rad=math.pi / 2.0,
    )
    plan = plan_parallel_track(spec, drift=WindDrift(wind_y_mps=-5.0))
    assert plan.mode is SweepMode.PARALLEL_TRACK
    assert len(plan.legs) >= 5
    assert plan.metrics.pod >= 0.85 - 1e-6
    assert plan.metrics.swept_area_m2 > plan.metrics.search_area_m2
    assert plan.waypoints[0].eta_s == 0.0
    assert plan.waypoints[-1].eta_s == pytest.approx(plan.metrics.total_time_s)


def test_mode_selection_and_replanning() -> None:
    square_spec = SweepSpec(Vec3(0.0, 0.0, 50.0), 120.0, 120.0, 30.0, 18.0, target_pod=0.75)
    wide_spec = SweepSpec(Vec3(0.0, 0.0, 50.0), 400.0, 120.0, 30.0, 18.0, target_pod=0.75)
    assert select_sweep_mode(square_spec, datum_uncertainty_m=20.0) is SweepMode.EXPANDING_SQUARE
    assert select_sweep_mode(square_spec, datum_uncertainty_m=90.0) is SweepMode.PARALLEL_TRACK
    assert select_sweep_mode(wide_spec, datum_uncertainty_m=10.0) is SweepMode.PARALLEL_TRACK

    first_plan = plan_sar_sweep(square_spec, datum_uncertainty_m=15.0)
    assert first_plan.mode is SweepMode.EXPANDING_SQUARE

    updated_drift = WindDrift(wind_x_mps=6.0, target_drift_x_mps=1.0, datum_elapsed_s=first_plan.metrics.total_time_s * 0.5)
    replanned = replan_remaining_sweep(
        square_spec,
        first_plan,
        elapsed_s=first_plan.metrics.total_time_s * 0.5,
        updated_drift=updated_drift,
        new_target_pod=0.92,
    )
    assert replanned.metrics.cumulative_pod >= 0.92 - 1e-5
    assert replanned.metrics.track_spacing_m < first_plan.metrics.track_spacing_m
    assert replanned.shifted_datum.x > first_plan.shifted_datum.x


def test_replan_remaining_sweep_preserves_prior_pod() -> None:
    spec = SweepSpec(Vec3(0.0, 0.0, 50.0), 120.0, 120.0, 30.0, 18.0, target_pod=0.5)
    prior_plan = plan_sar_sweep(spec, mode=SweepMode.EXPANDING_SQUARE, prior_pod=0.6)
    assert prior_plan.metrics.cumulative_pod == pytest.approx(0.8, abs=1e-4)

    drift = WindDrift()
    replan_zero = replan_remaining_sweep(spec, prior_plan, elapsed_s=0.0, updated_drift=drift)
    assert replan_zero.metrics.cumulative_pod == pytest.approx(0.8, abs=1e-4)

    replan_half = replan_remaining_sweep(
        spec, prior_plan, elapsed_s=prior_plan.metrics.total_time_s * 0.5, updated_drift=drift
    )
    assert replan_half.metrics.cumulative_pod == pytest.approx(0.85, abs=1e-4)

    replan_full = replan_remaining_sweep(
        spec, prior_plan, elapsed_s=prior_plan.metrics.total_time_s, updated_drift=drift
    )
    assert replan_full.metrics.cumulative_pod == pytest.approx(0.9, abs=1e-4)

    replan_target = replan_remaining_sweep(
        spec, prior_plan, elapsed_s=0.0, updated_drift=drift, new_target_pod=0.7
    )
    assert replan_target.metrics.pod == pytest.approx(0.25, abs=1e-3)
    assert replan_target.metrics.cumulative_pod == pytest.approx(0.7, abs=1e-3)


def test_replan_rejects_remaining_target_below_pod_floor() -> None:
    spec = SweepSpec(Vec3(0.0, 0.0, 50.0), 120.0, 120.0, 30.0, 18.0, target_pod=0.5)
    prior = plan_sar_sweep(spec, mode=SweepMode.EXPANDING_SQUARE, prior_pod=0.6)
    drift = WindDrift()

    just_above = replan_remaining_sweep(
        spec, prior, elapsed_s=0.0, updated_drift=drift, new_target_pod=0.6001
    )
    assert just_above.metrics.pod == pytest.approx(0.0002499999999997505)
    assert just_above.metrics.total_time_s == pytest.approx(13333.333115180478)

    at_floor = replan_remaining_sweep(
        spec, prior, elapsed_s=0.0, updated_drift=drift, new_target_pod=0.6000400000000001
    )
    assert at_floor.metrics.pod == pytest.approx(0.00010000000000009991)

    for target in (0.60004, 0.60001):
        with pytest.raises(ValueError, match="remaining pod target must be at least 1e-4"):
            replan_remaining_sweep(
                spec, prior, elapsed_s=0.0, updated_drift=drift, new_target_pod=target
            )


def test_subthreshold_positive_segment_is_rejected() -> None:
    spec = SweepSpec(Vec3(0, 0, 0), 100, 100, 20, 15)
    drift = WindDrift()

    def plan(d: float):
        pts = [Vec3(0, 0, 50), Vec3(d, 0, 50)]
        return _compile_sweep_plan(SweepMode.PARALLEL_TRACK, spec, drift, pts, 20.0)

    zero = plan(0.0)
    assert len(zero.legs) == 0
    assert zero.metrics.total_distance_m == 0.0

    near = plan(1.000001e-9)
    assert len(near.legs) == 1
    assert near.metrics.total_distance_m == 1.000001e-9

    kept = plan(1e-8)
    assert len(kept.legs) == 1
    assert kept.metrics.total_distance_m == 1e-8

    with pytest.raises(ValueError, match="segment length must exceed 1e-9"):
        plan(1e-9)


def test_plan_parallel_track_drops_extra_track_past_integer() -> None:
    triple_tenth = 0.1 + 0.1 + 0.1
    cases = [
        (triple_tenth, 5, 6),
        (0.3, 5, 6),
        (0.1, 1, 2),
        (0.2, 3, 4),
    ]
    for height, leg_count, waypoint_count in cases:
        spec = SweepSpec(
            Vec3(0.0, 0.0, 0.0),
            1.0,
            height,
            0.1,
            10.0,
            altitude_m=0.0,
            overlap_ratio=0.0,
        )
        plan = plan_parallel_track(spec)
        assert len(plan.legs) == leg_count
        assert len(plan.waypoints) == waypoint_count


def test_plan_expanding_square_drops_extra_loop_past_integer() -> None:
    triple_tenth = 0.1 + 0.1 + 0.1
    cases = [
        (triple_tenth, 6, 7),
        (0.3, 6, 7),
        (0.1, 2, 3),
        (0.2, 4, 5),
    ]
    for side, leg_count, waypoint_count in cases:
        spec = SweepSpec(
            Vec3(0.0, 0.0, 0.0),
            side,
            side,
            0.1,
            10.0,
            altitude_m=0.0,
            overlap_ratio=0.0,
        )
        plan = plan_adaptive_expanding_square(spec)
        assert len(plan.legs) == leg_count
        assert len(plan.waypoints) == waypoint_count

