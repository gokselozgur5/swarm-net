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


def test_pitot_residual_detects_blockage_and_ignores_low_speed() -> None:
    cfg = IcingGuardConfig(ema_alpha=1.0, min_expected_airspeed_mps=8.0, pitot_residual_warn_mps=3.5, pitot_residual_critical_mps=6.5)
    hover = analyze_pitot_residual(0.5, 2.0, wind_head_mps=1.0, cfg=cfg)
    assert hover.blockage_suspected is False
    blocked = analyze_pitot_residual(3.0, 14.0, wind_head_mps=2.0, cfg=cfg)
    assert blocked.expected_airspeed_mps == pytest.approx(16.0)
    assert blocked.residual_mps == pytest.approx(13.0)
    assert blocked.residual_critical is True and blocked.blockage_suspected is True


def test_guard_advisory_descend_rth_latch_and_reset() -> None:
    cfg = IcingGuardConfig(ema_alpha=1.0, latch_confirm_steps=2)
    guard = IcingGuard(cfg)
    nom = guard.evaluate(IcingSample(0.0, 15.0, 5.0, 14.5, 14.0, 20.0, 19.8))
    assert nom.severity == IcingSeverity.NOMINAL and nom.action == IcingGuardAction.CONTINUE
    adv = guard.evaluate(IcingSample(1.0, 1.0, -1.0, 14.2, 14.0, 20.0, 19.5))
    assert adv.severity == IcingSeverity.ADVISORY and adv.action == IcingGuardAction.ENABLE_PITOT_HEAT
    warn = guard.evaluate(IcingSample(2.0, -2.0, -3.0, 14.0, 14.0, 20.0, 16.5))
    assert warn.severity == IcingSeverity.WARNING and warn.action == IcingGuardAction.DESCEND_WARM_LAYER
    c1 = guard.evaluate(IcingSample(3.0, -5.0, -5.5, 2.0, 15.0, 20.0, 14.0))
    assert c1.severity == IcingSeverity.WARNING and c1.rth_latched is False
    c2 = guard.evaluate(IcingSample(4.0, -5.0, -5.5, 2.0, 15.0, 20.0, 14.0))
    assert c2.severity == IcingSeverity.CRITICAL and c2.action == IcingGuardAction.RETURN_TO_HOME and c2.rth_latched is True
    warm = guard.evaluate(IcingSample(5.0, 18.0, 5.0, 15.0, 15.0, 20.0, 20.0))
    assert warm.action == IcingGuardAction.RETURN_TO_HOME and warm.rth_latched is True
    guard.reset()
    recovered = guard.evaluate(IcingSample(6.0, 18.0, 5.0, 15.0, 15.0, 20.0, 20.0))
    assert recovered.severity == IcingSeverity.NOMINAL and recovered.rth_latched is False
    with pytest.raises(ValueError):
        guard.evaluate(IcingSample(6.0, 18.0, 5.0, 15.0, 15.0, 20.0, 20.0))


def test_equal_residual_stays_exact() -> None:
    cfg = IcingGuardConfig(ema_alpha=0.3)
    prev: float | None = None
    for _ in range(10):
        report = analyze_pitot_residual(0.1, 0.0, wind_head_mps=0.0, prev_ema_residual=prev, cfg=cfg)
        prev = report.ema_residual_mps
    assert report.ema_residual_mps == 0.1
    prev = None
    for _ in range(10):
        report = analyze_pitot_residual(0.5, 0.0, wind_head_mps=0.0, prev_ema_residual=prev, cfg=cfg)
        prev = report.ema_residual_mps
    assert report.ema_residual_mps == 0.5
    report = analyze_pitot_residual(0.1, 0.0, wind_head_mps=0.0, cfg=cfg)
    assert report.ema_residual_mps == 0.1
    r1 = analyze_pitot_residual(0.1, 0.0, wind_head_mps=0.0, cfg=cfg)
    r2 = analyze_pitot_residual(0.2, 0.0, wind_head_mps=0.0, prev_ema_residual=r1.ema_residual_mps, cfg=cfg)
    assert r2.ema_residual_mps == 0.13


def test_rejects_invalid_prev_ema() -> None:
    for bad in (float("nan"), float("inf"), -0.1):
        with pytest.raises(ValueError):
            analyze_thrust_efficiency(20.0, 18.0, prev_ema_drop=bad)
        with pytest.raises(ValueError):
            analyze_pitot_residual(15.0, 15.0, prev_ema_residual=bad)

