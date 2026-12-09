import math
import pytest

from swarm_net.aoa_stall_limiter import (
    AoaConfig,
    StallLevel,
    estimate_aoa_deg,
    evaluate_aoa_limiter,
    validate_config,
)


def _cfg() -> AoaConfig:
    return AoaConfig(
        warn_aoa_deg=10.0,
        crit_aoa_deg=14.0,
        max_pitch_up_deg=20.0,
        pitch_down_override_deg=-5.0,
    )


def test_nominal_warning_and_critical_clamp():
    cfg = _cfg()
    nom = evaluate_aoa_limiter(5.0, 15.0, cfg)
    assert nom.level == StallLevel.NORMAL
    assert nom.clamped_pitch_deg == 15.0
    warn = evaluate_aoa_limiter(11.0, 15.0, cfg)
    assert warn.level == StallLevel.WARNING
    assert warn.clamped_pitch_deg == 10.0
    crit = evaluate_aoa_limiter(15.0, 15.0, cfg)
    assert crit.level == StallLevel.CRITICAL
    assert crit.clamped_pitch_deg == -5.0


def test_guards_and_estimation():
    cfg = _cfg()
    with pytest.raises(ValueError):
        evaluate_aoa_limiter(math.nan, 0.0, cfg)
    with pytest.raises(ValueError):
        validate_config(AoaConfig(15.0, 14.0, 20.0, -5.0))
    assert abs(estimate_aoa_deg(20.0, 0.0)) < 1e-9
    with pytest.raises(ValueError):
        estimate_aoa_deg(0.0, 1.0)
