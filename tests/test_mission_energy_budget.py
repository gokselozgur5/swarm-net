import math
import pytest

from swarm_net.mission_energy_budget import EnergyBudgetConfig, evaluate_energy_budget


def _cfg() -> EnergyBudgetConfig:
    return EnergyBudgetConfig(
        battery_capacity_wh=100.0,
        reserve_fraction=0.2,
        cruise_speed_mps=20.0,
        cruise_power_w=200.0,
    )


def test_feasible_with_headwind_margin() -> None:
    rep = evaluate_energy_budget(_cfg(), soc_fraction=0.7, rtl_distance_m=3600.0, headwind_mps=5.0)
    assert rep.feasible is True
    assert math.isclose(rep.remaining_energy_wh, 50.0)
    assert math.isclose(rep.rtl_energy_required_wh, 200.0 * (3600.0 / 15.0) / 3600.0)


def test_infeasible_below_reserve() -> None:
    rep = evaluate_energy_budget(_cfg(), soc_fraction=0.15, rtl_distance_m=100.0)
    assert rep.feasible is False
    assert rep.remaining_energy_wh == 0.0


def test_rejects_nan_and_excess_headwind() -> None:
    with pytest.raises(ValueError):
        evaluate_energy_budget(_cfg(), soc_fraction=float("nan"), rtl_distance_m=100.0)
    with pytest.raises(ValueError):
        evaluate_energy_budget(_cfg(), soc_fraction=0.8, rtl_distance_m=100.0, headwind_mps=20.0)
