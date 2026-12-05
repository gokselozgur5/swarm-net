"""Unit tests for airframe icing and pitot blockage guard."""

import pytest

from swarm_net.icing_guard import (
    IcingGuard,
    IcingGuardAction,
    IcingGuardConfig,
    IcingSample,
    IcingSeverity,
    analyze_pitot_residual,
    analyze_thrust_efficiency,
    assess_atmospheric_icing,
    validate_icing_guard_config,
)


def test_config_validation_rejects_invalid_thresholds() -> None:
    validate_icing_guard_config(IcingGuardConfig())
    with pytest.raises(ValueError):
        validate_icing_guard_config(IcingGuardConfig(icing_min_oat_c=5.0, severe_min_oat_c=0.0))
    with pytest.raises(ValueError):
        validate_icing_guard_config(IcingGuardConfig(dewpoint_spread_severe_c=4.0, dewpoint_spread_warn_c=3.0))
    with pytest.raises(ValueError):
        validate_icing_guard_config(IcingGuardConfig(thrust_drop_warn_ratio=0.30, thrust_drop_critical_ratio=0.20))
    with pytest.raises(ValueError):
        validate_icing_guard_config(IcingGuardConfig(ema_alpha=0.0))


def test_atmospheric_icing_risk_and_thrust_drop() -> None:
    cfg = IcingGuardConfig(ema_alpha=0.5)
    warm = assess_atmospheric_icing(12.0, 11.0, cfg)
    assert warm.in_icing_band is False and warm.risk_score == 0.0
    sev = assess_atmospheric_icing(-4.0, -4.8, cfg)
    assert sev.in_severe_band is True and sev.moisture_severe is True and sev.risk_score == pytest.approx(1.0)
    t1 = analyze_thrust_efficiency(20.0, 14.0, prev_ema_drop=None, cfg=cfg)
    assert t1.drop_ratio == pytest.approx(0.30) and t1.drop_critical is True
    t2 = analyze_thrust_efficiency(20.0, 18.0, prev_ema_drop=t1.ema_drop_ratio, cfg=cfg)
    assert t2.ema_drop_ratio == pytest.approx(0.20) and t2.drop_warn is True and t2.drop_critical is False
