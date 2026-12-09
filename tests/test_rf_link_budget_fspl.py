import math
import pytest

from swarm_net.rf_link_budget_fspl import (
    LinkBudgetConfig,
    compute_fspl_db,
    compute_link_budget,
)


def _sample_cfg(**overrides) -> LinkBudgetConfig:
    base = dict(
        tx_power_dbm=20.0,
        tx_gain_dbi=2.0,
        rx_gain_dbi=5.0,
        cable_loss_db=1.0,
        rx_sensitivity_dbm=-95.0,
        freq_hz=2.4e9,
        distance_m=1000.0,
    )
    base.update(overrides)
    return LinkBudgetConfig(**base)


def test_fspl_2_4ghz_1km():
    assert math.isclose(compute_fspl_db(1000.0, 2.4e9), 100.044, abs_tol=0.01)


def test_link_budget_and_max_range_roundtrip():
    cfg = _sample_cfg()
    res = compute_link_budget(cfg)
    assert math.isclose(res.rx_power_dbm, 26.0 - res.fspl_db, abs_tol=1e-9)
    assert math.isclose(res.fade_margin_db, res.rx_power_dbm - cfg.rx_sensitivity_dbm, abs_tol=1e-9)
    at_max = compute_fspl_db(res.max_range_m, cfg.freq_hz)
    assert math.isclose(26.0 - at_max, cfg.rx_sensitivity_dbm, abs_tol=1e-6)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"freq_hz": 0.0},
        {"freq_hz": -1.0},
        {"distance_m": 0.0},
        {"distance_m": -5.0},
        {"cable_loss_db": -0.1},
        {"tx_power_dbm": math.nan},
        {"distance_m": math.inf},
    ],
)
def test_invalid_inputs(kwargs):
    with pytest.raises(ValueError):
        compute_link_budget(_sample_cfg(**kwargs))
