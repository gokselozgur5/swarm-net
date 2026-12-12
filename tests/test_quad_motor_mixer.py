"""Unit tests for the Python X-quadrotor motor mixer."""

import math
import pytest

from swarm_net.quad_motor_mixer import MixerCommand, MixerConfig, mix_quad_motors


def test_half_pwm_rounds_away_from_zero():
    assert mix_quad_motors(MixerCommand(0.0025, 0.0, 0.0, 0.0)) == (1003, 1003, 1003, 1003)


def test_hover_and_axis_signs():
    assert mix_quad_motors(MixerCommand(0.5, 0.0, 0.0, 0.0)) == (1500, 1500, 1500, 1500)
    assert mix_quad_motors(MixerCommand(0.5, 0.1, 0.0, 0.0)) == (1400, 1400, 1600, 1600)


def test_desaturation_preserves_authority():
    assert mix_quad_motors(MixerCommand(0.95, 0.2, 0.0, 0.0)) == (1600, 1600, 2000, 2000)
    assert mix_quad_motors(MixerCommand(0.05, 0.2, 0.0, 0.0)) == (1000, 1000, 1400, 1400)
    assert mix_quad_motors(MixerCommand(0.5, 1.0, 0.0, 0.0)) == (1000, 1000, 2000, 2000)


def test_guards_reject_invalid_inputs():
    with pytest.raises(ValueError, match="Non-finite"):
        mix_quad_motors(MixerCommand(math.nan, 0.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="Invalid PWM"):
        mix_quad_motors(MixerCommand(0.5, 0.0, 0.0, 0.0), MixerConfig(1800, 1200))
