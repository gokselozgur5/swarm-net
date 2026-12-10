"""Unit tests for patrol_battery_gate."""

import math
import pytest

from swarm_net.patrol_battery_gate import (
    BatteryGateConfig,
    BatteryGateInput,
    PatrolBatteryDecision,
    evaluate_patrol_battery,
)


def _default_cfg() -> BatteryGateConfig:
    return BatteryGateConfig(
        min_reserve_soc=0.20,
        emergency_soc=0.10,
        soc_per_meter=0.001,
    )


def test_invalid_inputs_rejected() -> None:
    cfg = _default_cfg()
    inp = BatteryGateInput(current_soc=0.8, distance_home_m=100.0, headwind_factor=1.0)

    with pytest.raises(ValueError):
        evaluate_patrol_battery(
            BatteryGateConfig(min_reserve_soc=0.20, emergency_soc=0.25, soc_per_meter=0.001),
            inp,
        )

    with pytest.raises(ValueError):
        evaluate_patrol_battery(
            cfg,
            BatteryGateInput(current_soc=math.nan, distance_home_m=100.0, headwind_factor=1.0),
        )

    with pytest.raises(ValueError):
        evaluate_patrol_battery(
            cfg,
            BatteryGateInput(current_soc=0.8, distance_home_m=-1.0, headwind_factor=1.0),
        )


def test_plenty_of_battery_continues_patrol() -> None:
    out = evaluate_patrol_battery(
        _default_cfg(),
        BatteryGateInput(current_soc=0.8, distance_home_m=100.0, headwind_factor=1.0),
    )
    assert out.decision == PatrolBatteryDecision.CONTINUE_PATROL
    assert out.margin_soc == pytest.approx(0.5)


def test_tight_reserve_returns_to_charge() -> None:
    out = evaluate_patrol_battery(
        _default_cfg(),
        BatteryGateInput(current_soc=0.35, distance_home_m=200.0, headwind_factor=1.0),
    )
    assert out.decision == PatrolBatteryDecision.RETURN_TO_CHARGE
    assert out.margin_soc == pytest.approx(-0.05)


def test_critical_battery_emergency_lands() -> None:
    out_low = evaluate_patrol_battery(
        _default_cfg(),
        BatteryGateInput(current_soc=0.09, distance_home_m=10.0, headwind_factor=1.0),
    )
    assert out_low.decision == PatrolBatteryDecision.EMERGENCY_LAND

    out_short = evaluate_patrol_battery(
        _default_cfg(),
        BatteryGateInput(current_soc=0.15, distance_home_m=200.0, headwind_factor=1.0),
    )
    assert out_short.decision == PatrolBatteryDecision.EMERGENCY_LAND
