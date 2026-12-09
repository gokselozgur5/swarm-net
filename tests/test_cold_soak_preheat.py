"""Unit tests for cold_soak_preheat."""

import math
from swarm_net.cold_soak_preheat import ColdSoakConfig, estimate_preheat


def test_already_warm_pack_is_takeoff_ready() -> None:
    est = estimate_preheat(18.0, -10.0)
    assert est.takeoff_ready is True
    assert est.reachable is True
    assert est.duration_s == 0.0
    assert est.energy_wh == 0.0


def test_subzero_pack_estimates_positive_duration_and_energy() -> None:
    cfg = ColdSoakConfig()
    est = estimate_preheat(-20.0, -20.0, cfg)
    assert est.takeoff_ready is False
    assert est.reachable is True
    assert 1000.0 < est.duration_s < 2000.0
    assert math.isclose(est.energy_wh, cfg.heater_power_w * est.duration_s / 3600.0, rel_tol=1e-9)
    assert 0.0 < est.soc_cost_frac < 1.0


def test_underpowered_heater_is_unreachable() -> None:
    cfg = ColdSoakConfig(heater_power_w=5.0, ambient_loss_w_per_k=1.0)
    est = estimate_preheat(-20.0, -20.0, cfg)
    assert est.reachable is False
    assert est.takeoff_ready is False
    assert est.duration_s == 0.0


def test_invalid_inputs_return_unreachable() -> None:
    assert estimate_preheat(math.nan, -10.0).reachable is False
    assert estimate_preheat(-10.0, -10.0, ColdSoakConfig(heater_power_w=0.0)).reachable is False
