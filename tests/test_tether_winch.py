"""Unit tests for tethered drone/UGV winch tension and catenary envelope."""

import math
import pytest

from swarm_net.models import Vec3
from swarm_net.tether_winch import (
    TetherState,
    WinchConfig,
    check_tether_envelope,
    compute_wind_drag_n,
    _min_parabolic_cable_z,
    estimate_catenary_and_tension,
    recommended_winch_payout_m,
    validate_winch_config,
)


def test_validate_winch_config_rejects_invalid_bounds() -> None:
    validate_winch_config(WinchConfig())
    for bad in (
        WinchConfig(max_tether_length_m=0.0),
        WinchConfig(min_tension_n=200.0, max_tension_n=180.0),
        WinchConfig(linear_mass_kg_per_m=-0.1),
        WinchConfig(min_elevation_deg=95.0),
    ):
        with pytest.raises(ValueError):
            validate_winch_config(bad)


def test_compute_wind_drag_ignores_parallel_wind_and_scales_quadratically() -> None:
    anchor = Vec3(0.0, 0.0, 0.0)
    drone = Vec3(0.0, 0.0, 40.0)
    parallel = compute_wind_drag_n(40.0, anchor, drone, Vec3(0.0, 0.0, 15.0))
    cross_5 = compute_wind_drag_n(40.0, anchor, drone, Vec3(5.0, 0.0, 0.0))
    cross_10 = compute_wind_drag_n(40.0, anchor, drone, Vec3(10.0, 0.0, 0.0))
    assert math.isclose(parallel, 0.0, abs_tol=1e-9)
    assert math.isclose(cross_10 / cross_5, 4.0, rel_tol=1e-6)
    assert math.isclose(compute_wind_drag_n(0.0, anchor, drone, Vec3(10.0, 0.0, 0.0)), 0.0)


def test_non_finite_wind_drag_raises() -> None:
    anchor = Vec3(0.0, 0.0, 0.0)
    drone = Vec3(10.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        compute_wind_drag_n(10.0, anchor, drone, Vec3(float("nan"), 0.0, 0.0))
    cross = compute_wind_drag_n(10.0, anchor, drone, Vec3(0.0, 5.0, 0.0))
    assert math.isclose(cross, 0.67375, rel_tol=1e-6)
    assert compute_wind_drag_n(0.0, anchor, drone, Vec3(0.0, 5.0, 0.0)) == 0.0


def test_non_finite_tether_position_raises() -> None:
    anchor = Vec3(0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        compute_wind_drag_n(10.0, anchor, Vec3(float("nan"), 0.0, 0.0), Vec3(0.0, 5.0, 0.0))


def test_non_finite_tether_length_raises() -> None:
    anchor = Vec3(0.0, 0.0, 0.0)
    drone = Vec3(10.0, 0.0, 0.0)
    wind = Vec3(0.0, 5.0, 0.0)
    with pytest.raises(ValueError):
        compute_wind_drag_n(float("nan"), anchor, drone, wind)
    cross = compute_wind_drag_n(10.0, anchor, drone, wind)
    assert math.isclose(cross, 0.67375, rel_tol=1e-6)
    assert compute_wind_drag_n(0.0, anchor, drone, wind) == 0.0
    assert compute_wind_drag_n(-1.0, anchor, drone, wind) == 0.0


def test_catenary_sag_and_wind_tension_increase() -> None:
    anchor = Vec3(0.0, 0.0, 1.0)
    drone = Vec3(20.0, 0.0, 21.0)
    calm = estimate_catenary_and_tension(TetherState(anchor, drone, paid_out_length_m=29.0))
    windy = estimate_catenary_and_tension(
        TetherState(anchor, drone, paid_out_length_m=29.0, wind_mps=Vec3(0.0, 14.0, 0.0))
    )
    assert calm.catenary_sag_m > 0.0
    assert calm.slack_m > 0.0
    assert windy.lateral_wind_force_n > 0.0
    assert windy.estimated_tension_n > calm.estimated_tension_n
    with pytest.raises(ValueError):
        estimate_catenary_and_tension(TetherState(anchor, drone, paid_out_length_m=-1.0))


def test_over_taut_and_slack_cable_clearance() -> None:
    anchor = Vec3(0.0, 0.0, 0.2)
    drone = Vec3(30.0, 0.0, 10.0)
    taut = estimate_catenary_and_tension(TetherState(anchor, drone, paid_out_length_m=30.0))
    slack = estimate_catenary_and_tension(TetherState(anchor, drone, paid_out_length_m=42.0))
    assert taut.estimated_tension_n > 180.0
    assert slack.catenary_sag_m > taut.catenary_sag_m
    assert slack.min_cable_clearance_m < anchor.z


def test_check_tether_envelope_nominal_and_recommended_payout() -> None:
    anchor = Vec3(0.0, 0.0, 1.0)
    drone = Vec3(20.0, 0.0, 41.0)
    payout = recommended_winch_payout_m(anchor, drone, target_sag_ratio=0.02)
    status = check_tether_envelope(
        TetherState(anchor, drone, paid_out_length_m=payout, wind_mps=Vec3(0.0, 8.0, 0.0))
    )
    assert status.safe is True
    assert status.violations == ()
    assert status.tension_ok and status.length_ok and status.clearance_ok and status.elevation_ok
    with pytest.raises(ValueError):
        recommended_winch_payout_m(anchor, drone, target_sag_ratio=0.3)


def test_check_tether_envelope_detects_all_violation_modes() -> None:
    anchor = Vec3(0.0, 0.0, 0.2)
    low_far = check_tether_envelope(TetherState(anchor, Vec3(60.0, 0.0, 1.0), paid_out_length_m=50.0))
    assert low_far.safe is False
    assert "insufficient_payout_for_chord" in low_far.violations
    assert "tension_above_max" in low_far.violations
    assert "altitude_below_clearance" in low_far.violations
    assert "elevation_below_min" in low_far.violations
    snag = check_tether_envelope(TetherState(anchor, Vec3(2.0, 0.0, 6.0), paid_out_length_m=10.0))
    assert "cable_ground_snag_risk" in snag.violations
    assert "tension_below_min" in snag.violations
    over_len = check_tether_envelope(TetherState(anchor, Vec3(0.0, 0.0, 50.0), paid_out_length_m=130.0))
    assert "max_tether_length_exceeded" in over_len.violations


def test_vertical_tether_at_recommended_payout_passes_tension_check() -> None:
    anchor = Vec3(0.0, 0.0, 0.0)
    drone = Vec3(0.0, 0.0, 100.0)
    payout = recommended_winch_payout_m(anchor, drone)
    status = check_tether_envelope(TetherState(anchor, drone, paid_out_length_m=payout))
    assert status.safe is True
    assert status.violations == ()
    assert math.isclose(status.estimate.estimated_tension_n, status.estimate.tether_weight_n, rel_tol=1e-3)


def test_tether_tension_decreases_with_elevation_for_fixed_chord_and_payout() -> None:
    anchor = Vec3(0.0, 0.0, 0.0)
    tensions = []
    for deg in (0.0, 15.0, 45.0, 75.0, 90.0):
        rad = math.radians(deg)
        drone = Vec3(80.0 * math.cos(rad), 0.0, 80.0 * math.sin(rad))
        est = estimate_catenary_and_tension(TetherState(anchor, drone, paid_out_length_m=80.1))
        tensions.append(est.estimated_tension_n)
    assert tensions[0] > tensions[2] > tensions[3] > tensions[4]
    assert tensions[1] > tensions[2]
    low_drone = Vec3(90.0 * math.cos(math.radians(15.0)), 0.0, 90.0 * math.sin(math.radians(15.0)))
    low_payout = recommended_winch_payout_m(anchor, low_drone)
    low_status = check_tether_envelope(TetherState(anchor, low_drone, paid_out_length_m=low_payout))
    assert "tension_above_max" in low_status.violations


def test_tether_winch_rejects_non_finite_inputs() -> None:
    anchor = Vec3(0.0, 0.0, 0.0)
    drone = Vec3(0.0, 0.0, 20.0)
    for bad in (float("nan"), float("inf")):
        with pytest.raises(ValueError, match="finite"):
            validate_winch_config(WinchConfig(max_tether_length_m=bad))
        with pytest.raises(ValueError, match="finite"):
            estimate_catenary_and_tension(TetherState(anchor, drone, paid_out_length_m=bad))


def test_chord_below_1e_6_is_rejected() -> None:
    anchor = Vec3(0.0, 0.0, 0.0)
    near = estimate_catenary_and_tension(
        TetherState(anchor, Vec3(2e-6, 0.0, 0.0), paid_out_length_m=10.0)
    )
    assert near.catenary_sag_m == pytest.approx(0.002738612513664538)
    with pytest.raises(ValueError, match="chord must exceed 1e-6"):
        estimate_catenary_and_tension(
            TetherState(anchor, Vec3(1e-6, 0.0, 0.0), paid_out_length_m=10.0)
        )
    for chord in (1e-7, 0.0):
        with pytest.raises(ValueError, match="chord must be at least 1e-6"):
            estimate_catenary_and_tension(
                TetherState(anchor, Vec3(chord, 0.0, 0.0), paid_out_length_m=10.0)
            )


def test_subthreshold_positive_cable_sag_is_rejected() -> None:
    assert _min_parabolic_cable_z(10.0, 10.0, 0.0) == pytest.approx(10.0)
    assert _min_parabolic_cable_z(10.0, 10.0, 1e-8) == pytest.approx(9.99999999)
    assert _min_parabolic_cable_z(10.0, 10.0, 1.000001e-9) == pytest.approx(9.999999998999998)
    with pytest.raises(ValueError, match="vertical sag must exceed 1e-9"):
        _min_parabolic_cable_z(10.0, 10.0, 1e-9)


def test_subthreshold_positive_wind_chord_is_rejected() -> None:
    anchor = Vec3(0.0, 0.0, 0.0)
    wind = Vec3(5.0, 0.0, 0.0)

    def drag(chord: float) -> float:
        return compute_wind_drag_n(10.0, anchor, Vec3(chord, 0.0, 0.0), wind)

    assert drag(0.0) == 0.6737500000000002
    assert drag(1.000001e-9) == 0.0
    assert drag(1e-8) == 0.0
    with pytest.raises(ValueError, match="chord must exceed 1e-9"):
        drag(1e-9)


def test_reject_chord_at_exactly_1e_6_for_catenary() -> None:
    anchor = Vec3(0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="chord must be at least 1e-6"):
        estimate_catenary_and_tension(TetherState(anchor, Vec3(0.0, 0.0, 0.0), paid_out_length_m=0.0))
    with pytest.raises(ValueError, match="chord must exceed 1e-6"):
        d = 1e-6
        estimate_catenary_and_tension(TetherState(anchor, Vec3(d, 0.0, 0.0), paid_out_length_m=d))
    d = 1.000001e-6
    est = estimate_catenary_and_tension(TetherState(anchor, Vec3(d, 0.0, 0.0), paid_out_length_m=d))
    assert est.catenary_sag_m == 0.0
    assert est.min_cable_clearance_m == 0.0
    d = 1e-5
    est = estimate_catenary_and_tension(TetherState(anchor, Vec3(d, 0.0, 0.0), paid_out_length_m=d))
    assert est.catenary_sag_m == 0.0
    assert est.min_cable_clearance_m == 0.0


def test_subthreshold_positive_payout_is_rejected() -> None:
    anchor = Vec3(0.0, 0.0, 0.0)
    drone = Vec3(10.0, 0.0, 10.0)

    def tension(payout: float) -> float:
        return estimate_catenary_and_tension(
            TetherState(anchor, drone, paid_out_length_m=payout)
        ).estimated_tension_n

    assert tension(0.0) == 0.0
    assert tension(1.000001e-9) == 35359.33905682786
    assert tension(1e-8) == 35359.33903433223
    with pytest.raises(ValueError, match="paid_out_length_m must exceed 1e-9"):
        tension(1e-9)
