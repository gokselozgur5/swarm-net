import math
import pytest

from swarm_net.mag_inclination_guard import (
    MagGuardConfig,
    MagSample,
    evaluate_mag_sample,
)


def _cfg() -> MagGuardConfig:
    return MagGuardConfig(
        ref_norm_ut=50.0,
        max_norm_rel_dev=0.15,
        ref_dip_deg=60.0,
        max_dip_dev_deg=10.0,
    )


def test_nominal_sample_passes() -> None:
    res = evaluate_mag_sample(MagSample(25.0, 0.0, 43.30127), _cfg())
    assert not res.is_emi_anomaly
    assert res.norm_ut == pytest.approx(50.0, abs=1e-3)
    assert res.dip_deg == pytest.approx(60.0, abs=1e-3)


def test_norm_and_dip_anomalies_flagged() -> None:
    assert evaluate_mag_sample(MagSample(35.0, 0.0, 60.62), _cfg()).is_emi_anomaly
    assert evaluate_mag_sample(MagSample(45.0, 0.0, 21.8), _cfg()).is_emi_anomaly
    assert evaluate_mag_sample(MagSample(0.0, 0.0, 0.0), _cfg()).is_emi_anomaly


def test_invalid_inputs_rejected() -> None:
    with pytest.raises(ValueError):
        evaluate_mag_sample(MagSample(math.nan, 0.0, 10.0), _cfg())
    bad_cfg = MagGuardConfig(0.0, 0.15, 60.0, 10.0)
    with pytest.raises(ValueError):
        evaluate_mag_sample(MagSample(25.0, 0.0, 43.3), bad_cfg)
