"""Unit tests for slung-load anti-sway damping and swing safety envelope."""

import math
import pytest

from swarm_net.payload_sling import (
    SlingConfig,
    SlingState,
    compute_damping_command,
    compute_total_swing_rad,
    estimate_cable_tension,
    evaluate_sling_envelope,
    validate_sling_config,
    validate_sling_state,
)


def test_validate_sling_config_and_state_reject_invalid_inputs() -> None:
    validate_sling_config(SlingConfig())
    for bad_cfg in (
        SlingConfig(cable_length_m=0.0),
        SlingConfig(max_swing_deg=90.0),
        SlingConfig(min_tension_n=50.0, max_tension_n=40.0),
        SlingConfig(rate_gain=-0.1),
    ):
        with pytest.raises(ValueError):
            validate_sling_config(bad_cfg)
    for bad_state in (
        SlingState(math.nan, 0.0, 0.0, 0.0),
        SlingState(math.pi * 0.5, 0.0, 0.0, 0.0),
    ):
        with pytest.raises(ValueError):
            validate_sling_state(bad_state)


def test_estimate_cable_tension_hover_slack_and_overload() -> None:
    cfg = SlingConfig(payload_mass_kg=2.0, min_tension_n=5.0, max_tension_n=40.0)
    hover = estimate_cable_tension(SlingState(0.0, 0.0, 0.0, 0.0), cfg)
    assert hover.tension_ok is True
    assert math.isclose(hover.cable_tension_n, 2.0 * cfg.gravity_mps2, rel_tol=1e-6)
    free_fall = estimate_cable_tension(SlingState(0.0, 0.0, 0.0, 0.0, vertical_accel_mps2=-10.5), cfg)
    assert free_fall.slack_risk is True and free_fall.cable_tension_n == 0.0
    high_spin = estimate_cable_tension(SlingState(0.0, 0.0, 3.0, 0.0), cfg)
    assert high_spin.overload_risk is True and high_spin.tension_ok is False
    assert compute_total_swing_rad(0.0, 0.0) == 0.0


def test_compute_damping_command_polarity_and_radial_saturation() -> None:
    cfg = SlingConfig(cable_length_m=4.0, max_accel_cmd_mps2=5.0)
    zero_cmd = compute_damping_command(SlingState(0.0, 0.0, 0.0, 0.0), cfg)
    assert zero_cmd.accel_x_mps2 == 0.0 and zero_cmd.accel_y_mps2 == 0.0
    assert zero_cmd.saturated is False and zero_cmd.natural_freq_rad_s > 0.0
    gentle = compute_damping_command(SlingState(0.1, -0.05, 0.2, -0.1), cfg)
    assert gentle.accel_x_mps2 > 0.0 and gentle.accel_y_mps2 < 0.0
    assert gentle.saturated is False and 0.0 < gentle.damping_ratio < 1.0
    large = compute_damping_command(SlingState(0.6, 0.4, 1.5, 1.0), cfg)
    assert large.saturated is True
    assert math.isclose(math.hypot(large.accel_x_mps2, large.accel_y_mps2), 5.0, rel_tol=1e-6)


def test_evaluate_sling_envelope_nominal_and_violation_modes() -> None:
    cfg = SlingConfig(max_swing_deg=15.0, max_rate_deg_s=30.0, min_tension_n=8.0, max_tension_n=60.0)
    nominal = evaluate_sling_envelope(SlingState(math.radians(5.0), 0.0, math.radians(6.0), 0.0), cfg)
    assert nominal.safe is True and nominal.violations == ()
    assert nominal.swing_margin_deg > 9.0
    wild = evaluate_sling_envelope(SlingState(math.radians(22.0), 0.0, math.radians(50.0), 0.0, -10.2), cfg)
    assert wild.safe is False
    assert "swing_angle_exceeded" in wild.violations
    assert "swing_rate_exceeded" in wild.violations
    assert "cable_slack_risk" in wild.violations
    heavy = evaluate_sling_envelope(SlingState(0.0, 0.0, 4.0, 0.0), cfg)
    assert "cable_overload_risk" in heavy.violations


def test_validate_sling_config_rejects_nonfinite_fields() -> None:
    for bad_cfg in (
        SlingConfig(cable_length_m=math.nan),
        SlingConfig(payload_mass_kg=math.inf),
        SlingConfig(angle_gain=math.nan),
        SlingConfig(rate_gain=math.inf),
    ):
        with pytest.raises(ValueError):
            validate_sling_config(bad_cfg)


def test_compute_total_swing_rad_rejects_nonfinite_angle() -> None:
    assert compute_total_swing_rad(0.0, 0.0) == 0.0
    assert compute_total_swing_rad(0.1, 0.0) == 0.09999999999999945
    with pytest.raises(ValueError, match="swing angles must be finite"):
        compute_total_swing_rad(float("nan"), 0.0)
