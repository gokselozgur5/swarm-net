"""Unit tests for wake vortex and rotor wash separation guard."""

import pytest

from swarm_net.wake_turbulence import (
    FollowerState,
    WakeAdvisoryAction,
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
