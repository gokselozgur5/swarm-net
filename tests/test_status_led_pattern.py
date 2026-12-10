import math
import pytest

from swarm_net.status_led_pattern import (
    LedPatternConfig,
    LedStatusFlags,
    synthesize_led_frame,
)


def test_rejects_invalid_inputs():
    with pytest.raises(ValueError):
        synthesize_led_frame(LedStatusFlags(), -0.1)
    with pytest.raises(ValueError):
        synthesize_led_frame(LedStatusFlags(), math.nan)
    with pytest.raises(ValueError):
        synthesize_led_frame(LedStatusFlags(), math.inf)
    with pytest.raises(ValueError):
        synthesize_led_frame(LedStatusFlags(), 0.0, LedPatternConfig(duty_cycle=1.5))


def test_failsafe_overrides_all_and_blinks():
    flags = LedStatusFlags(failsafe=True, low_battery=True, gps_lock=True, armed=True)
    on = synthesize_led_frame(flags, 0.0)
    off = synthesize_led_frame(flags, 0.2)
    assert on.waveform == "blink"
    assert (on.r, on.g, on.b) == (1.0, 0.0, 0.0)
    assert (off.r, off.g, off.b) == (0.0, 0.0, 0.0)


def test_armed_gps_solid_and_breathe_peak():
    solid = synthesize_led_frame(LedStatusFlags(armed=True, gps_lock=True), 0.3)
    assert solid.waveform == "solid"
    assert (solid.r, solid.g, solid.b) == (0.0, 1.0, 0.0)

    peak = synthesize_led_frame(LedStatusFlags(), 1.0)
    assert peak.waveform == "breathe"
    assert math.isclose(peak.g, 0.5, rel_tol=1e-12)
