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
