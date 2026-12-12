import math
from dataclasses import replace

import pytest

from swarm_net.propeller_icing_drag import IcingDragConfig, estimate_icing_drag


def test_clean_outside_icing_band():
    est = estimate_icing_drag(1.0, 300.0, 10.0, 0.35)
    assert est.ice_thickness_mm == 0.0
    assert est.drag_factor == 1.0
    assert est.power_penalty_factor == 1.0
    assert est.effective_hover_margin == pytest.approx(0.35)
    assert est.safety_alert is False


def test_icing_degrades_margin_and_alerts():
    est = estimate_icing_drag(2.0, 600.0, -5.0, 0.22)
    assert est.ice_thickness_mm == pytest.approx(1.6)
    assert est.drag_factor > 1.0
    assert est.power_penalty_factor > 1.0
    assert est.effective_hover_margin < 0.15
    assert est.safety_alert is True


@pytest.mark.parametrize("bad_val", [math.nan, math.inf, -math.inf, -0.1])
def test_invalid_inputs_raise(bad_val):
    with pytest.raises(ValueError):
        estimate_icing_drag(bad_val, 10.0, -2.0, 0.3, IcingDragConfig())


def test_non_finite_min_hover_margin_raises():
    cfg = IcingDragConfig(min_hover_margin_ratio=float("nan"))
    with pytest.raises(ValueError):
        estimate_icing_drag(0, 0, 20, 0.05, cfg)


def test_non_finite_icing_temp_upper_raises():
    cfg = IcingDragConfig(icing_temp_upper_c=float("nan"))
    with pytest.raises(ValueError):
        estimate_icing_drag(1.0, 60.0, 0.0, 0.5, cfg)


def test_non_finite_accretion_rate_raises():
    cfg = IcingDragConfig(accretion_rate_coeff=float("nan"))
    with pytest.raises(ValueError):
        estimate_icing_drag(1.0, 60.0, 0.0, 0.5, cfg)


def test_non_finite_power_penalty_raises():
    cfg = IcingDragConfig(power_penalty_coeff=float("nan"))
    with pytest.raises(ValueError):
        estimate_icing_drag(1.0, 60.0, 0.0, 0.5, cfg)


def test_non_finite_drag_penalty_raises():
    cfg = IcingDragConfig(drag_penalty_coeff=float("nan"))
    with pytest.raises(ValueError):
        estimate_icing_drag(1.0, 60.0, 0.0, 0.5, cfg)


def test_negative_power_penalty_coeff_raises():
    est = estimate_icing_drag(
        lwc_g_m3=1.0, exposure_s=60.0, temp_c=0.0, base_hover_margin=0.5
    )
    assert est.safety_alert is False
    assert est.effective_hover_margin == 0.47528517110266155
    cfg = replace(IcingDragConfig(), power_penalty_coeff=-20.0)
    with pytest.raises(ValueError):
        estimate_icing_drag(
            lwc_g_m3=1.0,
            exposure_s=60.0,
            temp_c=0.0,
            base_hover_margin=0.5,
            config=cfg,
        )


def test_negative_accretion_rate_coeff_raises():
    est = estimate_icing_drag(
        lwc_g_m3=1.0, exposure_s=60.0, temp_c=0.0, base_hover_margin=0.5
    )
    assert est.ice_thickness_mm == 0.08
    cfg = replace(IcingDragConfig(), accretion_rate_coeff=-1.0)
    with pytest.raises(ValueError):
        estimate_icing_drag(
            lwc_g_m3=1.0,
            exposure_s=60.0,
            temp_c=0.0,
            base_hover_margin=0.5,
            config=cfg,
        )


def test_inverted_icing_temperature_band_raises():
    est = estimate_icing_drag(
        lwc_g_m3=1.0, exposure_s=60.0, temp_c=0.0, base_hover_margin=0.5
    )
    assert est.ice_thickness_mm == 0.08
    cfg = replace(
        IcingDragConfig(), icing_temp_lower_c=2.0, icing_temp_upper_c=-20.0
    )
    with pytest.raises(ValueError, match="icing temperature band must be ordered"):
        estimate_icing_drag(
            lwc_g_m3=1.0,
            exposure_s=60.0,
            temp_c=0.0,
            base_hover_margin=0.5,
            config=cfg,
        )


def test_negative_min_hover_margin_ratio_raises():
    est = estimate_icing_drag(
        lwc_g_m3=1.0, exposure_s=60.0, temp_c=0.0, base_hover_margin=0.1
    )
    assert est.safety_alert is True
    cfg = replace(IcingDragConfig(), min_hover_margin_ratio=-1.0)
    with pytest.raises(ValueError, match="min_hover_margin_ratio must be non-negative"):
        estimate_icing_drag(
            lwc_g_m3=1.0,
            exposure_s=60.0,
            temp_c=0.0,
            base_hover_margin=0.1,
            config=cfg,
        )


def test_negative_drag_penalty_coeff_raises():
    est = estimate_icing_drag(
        lwc_g_m3=1.0, exposure_s=60.0, temp_c=0.0, base_hover_margin=0.5
    )
    assert est.drag_factor == 1.036
    cfg = replace(IcingDragConfig(), drag_penalty_coeff=-20.0)
    with pytest.raises(ValueError):
        estimate_icing_drag(
            lwc_g_m3=1.0,
            exposure_s=60.0,
            temp_c=0.0,
            base_hover_margin=0.5,
            config=cfg,
        )
