"""Unit tests for wake vortex and rotor wash separation guard."""

import math
from dataclasses import replace

import pytest

from swarm_net.wake_turbulence import (
    FollowerState,
    InducedVelocityReport,
    WakeAdvisoryAction,
    WakeConeGeometry,
    WakeSeverity,
    WakeSourceState,
    WakeTurbulenceConfig,
    WakeTurbulenceGuard,
    compute_induced_tangential_velocity,
    compute_wake_cone_geometry,
    recommend_wake_separation,
    validate_wake_turbulence_config,
)


def test_config_validation_rejects_invalid_bounds() -> None:
    validate_wake_turbulence_config(WakeTurbulenceConfig())
    with pytest.raises(ValueError):
        validate_wake_turbulence_config(WakeTurbulenceConfig(cone_half_angle_deg=75.0))
    with pytest.raises(ValueError):
        validate_wake_turbulence_config(WakeTurbulenceConfig(safe_tangential_mps=5.0, warn_tangential_mps=4.0))
    with pytest.raises(ValueError):
        validate_wake_turbulence_config(WakeTurbulenceConfig(hold_confirm_steps=0))


def test_wake_cone_geometry_forward_and_hover_wash() -> None:
    cfg = WakeTurbulenceConfig(cone_half_angle_deg=10.0, downwash_sink_mps=1.0)
    leader = WakeSourceState("lead", (0.0, 0.0, 50.0), (10.0, 0.0, 0.0), mass_kg=25.0, wingspan_or_rotor_m=2.0)
    behind = FollowerState("trail", (-20.0, 0.5, 48.0))
    geom = compute_wake_cone_geometry(leader, behind, cfg)
    assert geom.is_hover_wash is False and geom.downstream_m == pytest.approx(20.0)
    assert geom.lateral_offset_m == pytest.approx(0.5) and geom.inside_cone is True
    ahead = FollowerState("front", (15.0, 0.0, 50.0))
    assert compute_wake_cone_geometry(leader, ahead, cfg).inside_cone is False
    hover_lead = WakeSourceState("hover", (0.0, 0.0, 30.0), (0.0, 0.0, 0.1), mass_kg=12.0, wingspan_or_rotor_m=1.6)
    under = FollowerState("under", (0.4, 0.0, 22.0))
    hgeom = compute_wake_cone_geometry(hover_lead, under, cfg)
    assert hgeom.is_hover_wash is True and hgeom.downstream_m == pytest.approx(8.0) and hgeom.inside_cone is True


def test_induced_tangential_velocity_decays_with_distance() -> None:
    cfg = WakeTurbulenceConfig(eddy_decay_rate_per_s=0.15)
    leader = WakeSourceState("lead", (0.0, 0.0, 40.0), (12.0, 0.0, 0.0), mass_kg=40.0, wingspan_or_rotor_m=2.4)
    near_g = compute_wake_cone_geometry(leader, FollowerState("f", (-12.0, 0.4, 39.0)), cfg)
    far_g = compute_wake_cone_geometry(leader, FollowerState("f", (-72.0, 0.4, 34.0)), cfg)
    near_v = compute_induced_tangential_velocity(leader, near_g, cfg)
    far_v = compute_induced_tangential_velocity(leader, far_g, cfg)
    assert near_v.tangential_velocity_mps > far_v.tangential_velocity_mps > 0.0
    assert near_v.decayed_circulation_m2_s > far_v.decayed_circulation_m2_s
    adv = recommend_wake_separation(far_g, far_v, cfg)
    assert adv.required_lateral_m > far_g.cone_radius_m


def test_separation_advisory_and_guard_latch_reset() -> None:
    cfg = WakeTurbulenceConfig(hold_confirm_steps=2, safe_tangential_mps=1.5, warn_tangential_mps=3.0, critical_tangential_mps=5.0)
    heavy = WakeSourceState("heavy", (0.0, 0.0, 60.0), (10.0, 0.0, 0.0), mass_kg=65.0, wingspan_or_rotor_m=2.0)
    light = WakeSourceState("light", (0.0, 25.0, 60.0), (10.0, 0.0, 0.0), mass_kg=5.0, wingspan_or_rotor_m=1.2)
    guard = WakeTurbulenceGuard(cfg)
    r1 = guard.evaluate(FollowerState("f1", (-6.0, 0.4, 59.3)), [light, heavy], 1.0)
    assert r1.dominant_source_id == "heavy" and r1.hold_latched is False
    assert r1.advisory.severity == WakeSeverity.WARNING
    r2 = guard.evaluate(FollowerState("f1", (-6.0, 0.4, 59.3)), [light, heavy], 2.0)
    assert r2.hold_latched is True and r2.advisory.action == WakeAdvisoryAction.HOLD_SEPARATION
    clear_r = guard.evaluate(FollowerState("f1", (15.0, 20.0, 75.0)), [heavy], 3.0)
    assert clear_r.hold_latched is True and clear_r.advisory.action == WakeAdvisoryAction.HOLD_SEPARATION
    for t, sources in [(4.0, []), (5.0, [heavy])]:
        missing = guard.evaluate(FollowerState("heavy", (15.0, 20.0, 75.0)), sources, t)
        assert missing.dominant_source_id is None
        assert missing.hold_latched
        assert missing.advisory.severity == WakeSeverity.CRITICAL
        assert missing.advisory.action == WakeAdvisoryAction.HOLD_SEPARATION
        assert missing.advisory.reason == "hold_latched"
    guard.reset()
    post_reset = guard.evaluate(FollowerState("f1", (15.0, 20.0, 75.0)), [heavy], 4.0)
    assert post_reset.hold_latched is False and post_reset.advisory.action == WakeAdvisoryAction.CLEAR
    with pytest.raises(ValueError):
        guard.evaluate(FollowerState("f1", (15.0, 20.0, 75.0)), [heavy], 4.0)


def test_wake_cone_vertical_and_steep_flight_radial_distance() -> None:
    cfg = WakeTurbulenceConfig()
    climb_2 = WakeSourceState("c2", (0.0, 0.0, 50.0), (0.0, 0.0, 2.0), mass_kg=5.0, wingspan_or_rotor_m=1.0)
    for drop_m in (2.0, 5.0, 10.0, 20.0):
        g = compute_wake_cone_geometry(climb_2, FollowerState("f", (0.0, 0.0, 50.0 - drop_m)), cfg)
        assert g.radial_offset_m == pytest.approx(0.0, abs=1e-9)
        assert g.inside_cone is True
    climb_5 = WakeSourceState("c5", (0.0, 0.0, 50.0), (0.0, 0.0, 5.0), mass_kg=5.0, wingspan_or_rotor_m=1.0)
    for pos in ((0.0, 30.0, 40.0), (30.0, 0.0, 40.0)):
        g = compute_wake_cone_geometry(climb_5, FollowerState("f", pos), cfg)
        assert g.radial_offset_m == pytest.approx(30.0, abs=1e-9)
        assert g.inside_cone is False
        rep = WakeTurbulenceGuard(cfg).evaluate(FollowerState("f", pos), [climb_5], 1.0)
        assert rep.advisory.severity == WakeSeverity.NOMINAL
    ang = math.radians(60.0)
    steep_climb = WakeSourceState("sc", (0.0, 0.0, 50.0), (6.0 * math.cos(ang), 0.0, 6.0 * math.sin(ang)), 5.0, 1.0)
    back_pos = (-10.0 * math.cos(ang), 0.0, 50.0 - 10.0 * math.sin(ang))
    g_climb = compute_wake_cone_geometry(steep_climb, FollowerState("f", back_pos), cfg)
    assert g_climb.radial_offset_m == pytest.approx(1.0, abs=1e-9)
    assert g_climb.inside_cone is True
    steep_desc = WakeSourceState("sd", (0.0, 0.0, 50.0), (6.0 * math.cos(ang), 0.0, -6.0 * math.sin(ang)), 5.0, 1.0)
    desc_back = (-10.0 * math.cos(ang), 0.0, 50.0 + 10.0 * math.sin(ang))
    g_desc = compute_wake_cone_geometry(steep_desc, FollowerState("f", desc_back), cfg)
    assert g_desc.radial_offset_m == pytest.approx(1.0, abs=1e-9)
    assert g_desc.inside_cone is True


def test_compute_induced_tangential_velocity_rejects_invalid_source_params() -> None:
    cfg = WakeTurbulenceConfig()
    valid_src = WakeSourceState("s1", (0.0, 0.0, 20.0), (10.0, 0.0, 0.0), mass_kg=4.0, wingspan_or_rotor_m=1.2)
    geom = compute_wake_cone_geometry(valid_src, FollowerState("f1", (-10.0, 0.0, 20.0)), cfg)
    for bad_mass, bad_span in ((0.0, 1.2), (-2.0, 1.2), (math.nan, 1.2), (4.0, 0.0), (4.0, -1.0)):
        bad_src = WakeSourceState("s1", (0.0, 0.0, 20.0), (10.0, 0.0, 0.0), mass_kg=bad_mass, wingspan_or_rotor_m=bad_span)
        with pytest.raises(ValueError):
            compute_induced_tangential_velocity(bad_src, geom, cfg)


def test_recommend_wake_separation_rejects_non_finite_velocity() -> None:
    geom = WakeConeGeometry(False, 40.0, 80.0, 80.0, 80.0, 5.0, 4.0, False)

    def report(speed: float) -> InducedVelocityReport:
        return InducedVelocityReport(1.0, 1.0, 0.35, speed, 0.0, speed)

    with pytest.raises(ValueError):
        recommend_wake_separation(geom, report(math.nan))
    warned = recommend_wake_separation(geom, report(5.0))
    assert warned.severity == WakeSeverity.WARNING
    nominal = recommend_wake_separation(geom, report(1.0))
    assert nominal.severity == WakeSeverity.NOMINAL
    assert nominal.action == WakeAdvisoryAction.CLEAR
    assert nominal.reason == "separation_safe"


def test_hover_wash_rejects_sink_below_age_floor() -> None:
    source = WakeSourceState("s", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 4.5, 1.0)
    follower = FollowerState("f", (0.0, 0.0, -10.0))
    slow = replace(WakeTurbulenceConfig(), downwash_sink_mps=1.2)
    geom = compute_wake_cone_geometry(source, follower, slow)
    assert geom.wake_age_s == pytest.approx(8.333333333333334)
    assert geom.is_hover_wash is True
    for sink in (0.1, 0.0):
        cfg = replace(WakeTurbulenceConfig(), downwash_sink_mps=sink)
        with pytest.raises(ValueError, match="downwash_sink_mps must be at least 0.5"):
            compute_wake_cone_geometry(source, follower, cfg)
    floor = replace(WakeTurbulenceConfig(), downwash_sink_mps=0.5)
    aged = compute_wake_cone_geometry(source, follower, floor)
    assert aged.wake_age_s == 20.0


def test_wake_cone_rejects_horizontal_speed_fraction_at_floor() -> None:
    follower = FollowerState("f", (10.0, 0.0, 0.0))
    pure_vertical = WakeSourceState("s", (0.0, 0.0, 0.0), (0.0, 0.0, 2.0), 1.0, 1.0)
    geom_pure = compute_wake_cone_geometry(pure_vertical, follower)
    assert geom_pure.lateral_offset_m == 10.0
    assert geom_pure.vertical_offset_m == 0.0

    at_floor = WakeSourceState(
        "s", (0.0, 0.0, 0.0), (2.000000000001e-06, 0.0, 2.0), 1.0, 1.0
    )
    with pytest.raises(ValueError, match="horizontal speed fraction must exceed 1e-6"):
        compute_wake_cone_geometry(at_floor, follower)

    for hx in (2.0000000000010003e-06, 2.0000020000009995e-06):
        source = WakeSourceState("s", (0.0, 0.0, 0.0), (hx, 0.0, 2.0), 1.0, 1.0)
        geom = compute_wake_cone_geometry(source, follower)
        assert geom.lateral_offset_m == 0.0
        assert geom.vertical_offset_m == -9.999999999995
