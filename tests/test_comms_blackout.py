"""Unit tests for RF communications blackout dead-reckoning and rally fallback."""

import math
import pytest

from swarm_net.comms_blackout import (
    BlackoutConfig,
    BlackoutTracker,
    DeadReckoningState,
    HazardZone,
    RallyPoint,
    compute_elapsed_blackout,
    estimate_drift_radius,
    evaluate_blackout,
    is_rally_point_safe,
    propagate_dead_reckoning,
    select_nearest_safe_rally,
    validate_blackout_config,
)
from swarm_net.models import Vec3


def test_validate_blackout_config_rejects_invalid_values() -> None:
    validate_blackout_config(BlackoutConfig())
    for bad in (
        BlackoutConfig(blackout_timeout_s=0.0),
        BlackoutConfig(max_drift_radius_m=-5.0),
        BlackoutConfig(base_drift_mps=-0.1),
        BlackoutConfig(wind_drift_gain=math.nan),
        BlackoutConfig(min_rally_clearance_m=-1.0),
    ):
        with pytest.raises(ValueError):
            validate_blackout_config(bad)


def test_elapsed_blackout_and_drift_radius_growth() -> None:
    assert math.isclose(compute_elapsed_blackout(10.0, 22.5), 12.5)
    with pytest.raises(ValueError):
        compute_elapsed_blackout(15.0, 14.0)
    cfg = BlackoutConfig(base_drift_mps=1.0, wind_drift_gain=0.5, max_drift_radius_m=50.0)
    calm = estimate_drift_radius(10.0, Vec3(0.0, 0.0, 0.0), cfg)
    windy = estimate_drift_radius(10.0, Vec3(4.0, 0.0, 0.0), cfg)
    capped = estimate_drift_radius(100.0, Vec3(4.0, 0.0, 0.0), cfg)
    assert math.isclose(calm, 10.0)
    assert math.isclose(windy, 30.0)
    assert math.isclose(capped, 50.0)


def test_dead_reckoning_and_rally_hazard_safety() -> None:
    pos = propagate_dead_reckoning(Vec3(10.0, 20.0, 50.0), Vec3(3.0, -2.0, 0.5), 4.0)
    assert pos == Vec3(22.0, 12.0, 52.0)
    hazard = HazardZone("jam-1", Vec3(100.0, 0.0, 50.0), radius_m=20.0)
    blocked = RallyPoint("r-blocked", Vec3(130.0, 0.0, 50.0))
    inactive = RallyPoint("r-off", Vec3(30.0, 0.0, 50.0), active=False)
    safe = RallyPoint("r-safe", Vec3(160.0, 0.0, 50.0))
    assert not is_rally_point_safe(blocked, drift_radius_m=10.0, hazards=[hazard], min_clearance_m=5.0)
    assert not is_rally_point_safe(inactive, drift_radius_m=10.0, hazards=[], min_clearance_m=5.0)
    assert is_rally_point_safe(safe, drift_radius_m=10.0, hazards=[hazard], min_clearance_m=5.0)


def test_select_nearest_safe_rally_prefers_closest_then_priority() -> None:
    hazards = [HazardZone("jam", Vec3(0.0, 0.0, 50.0), radius_m=25.0)]
    r_near_unsafe = RallyPoint("r1", Vec3(30.0, 0.0, 50.0), priority=5)
    r_tie_low = RallyPoint("r2", Vec3(100.0, 0.0, 50.0), priority=1)
    r_tie_high = RallyPoint("r3", Vec3(100.0, 0.0, 50.0), priority=4)
    r_far = RallyPoint("r4", Vec3(200.0, 0.0, 50.0), priority=10)
    match = select_nearest_safe_rally(
        Vec3(40.0, 0.0, 50.0),
        drift_radius_m=10.0,
        rally_points=[r_near_unsafe, r_tie_low, r_tie_high, r_far],
        hazards=hazards,
        cfg=BlackoutConfig(min_rally_clearance_m=5.0),
    )
    assert match is not None
    assert match[0].rally_id == "r3"
    assert math.isclose(match[1], 60.0)
    assert select_nearest_safe_rally(Vec3(0.0, 0.0, 50.0), 10.0, [r_near_unsafe], hazards) is None


def test_evaluate_blackout_threshold_and_fallback_trigger() -> None:
    cfg = BlackoutConfig(blackout_timeout_s=10.0, base_drift_mps=1.0, min_rally_clearance_m=5.0)
    rallies = [RallyPoint("r-home", Vec3(100.0, 0.0, 50.0))]
    pre = evaluate_blackout(
        DeadReckoningState(Vec3(0.0, 0.0, 50.0), Vec3(5.0, 0.0, 0.0), last_contact_s=10.0, current_time_s=18.0),
        rallies,
        cfg=cfg,
    )
    assert not pre.in_blackout
    assert not pre.fallback_triggered
    assert pre.selected_rally is None
    assert pre.estimated_pos == Vec3(40.0, 0.0, 50.0)
    post = evaluate_blackout(
        DeadReckoningState(Vec3(0.0, 0.0, 50.0), Vec3(5.0, 0.0, 0.0), last_contact_s=10.0, current_time_s=22.0),
        rallies,
        cfg=cfg,
    )
    assert post.in_blackout
    assert post.fallback_triggered
    assert post.selected_rally == rallies[0]
    assert math.isclose(post.distance_to_rally_m or 0.0, 40.0)


def test_blackout_tracker_lifecycle_and_contact_reset() -> None:
    tracker = BlackoutTracker(BlackoutConfig(blackout_timeout_s=8.0, base_drift_mps=0.5))
    rallies = [RallyPoint("r-east", Vec3(80.0, 0.0, 30.0))]
    with pytest.raises(ValueError):
        tracker.step(1.0, rallies)
    tracker.record_contact(Vec3(0.0, 0.0, 30.0), Vec3(2.0, 0.0, 0.0), timestamp_s=10.0)
    with pytest.raises(ValueError):
        tracker.record_contact(Vec3(0.0, 0.0, 30.0), Vec3(2.0, 0.0, 0.0), timestamp_s=9.0)
    est1 = tracker.step(20.0, rallies)
    assert est1.in_blackout and est1.fallback_triggered
    tracker.record_contact(Vec3(25.0, 0.0, 30.0), Vec3(1.0, 0.0, 0.0), timestamp_s=21.0)
    est2 = tracker.step(24.0, rallies)
    assert not est2.in_blackout
    assert math.isclose(est2.elapsed_s, 3.0)
