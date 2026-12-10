"""Unit tests for patrol_round_trip."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_round_trip import RoundTripInput, evaluate_round_trip


def _cfg() -> BatteryGateConfig:
    return BatteryGateConfig(min_reserve_soc=0.20, emergency_soc=0.10, soc_per_meter=0.001)


def _trip(leg: float, home: float, soc: float) -> RoundTripInput:
    return RoundTripInput(leg_m=leg, home_m=home, current_soc=soc, headwind_factor=1.0)


def test_continue_when_leg_plus_home_fits_the_reserve() -> None:
    out = evaluate_round_trip(_cfg(), _trip(100.0, 100.0, 0.80))
    assert out.decision == PatrolBatteryDecision.CONTINUE_PATROL
    assert out.required_rth_soc == pytest.approx(0.20, abs=1e-12)
    assert out.margin_soc == pytest.approx(0.40, abs=1e-12)


def test_return_when_the_reserve_is_eaten() -> None:
    out = evaluate_round_trip(_cfg(), _trip(100.0, 50.0, 0.30))
    assert out.decision == PatrolBatteryDecision.RETURN_TO_CHARGE
    assert out.margin_soc == pytest.approx(-0.05, abs=1e-12)


def test_rejects_a_negative_leg() -> None:
    with pytest.raises(ValueError, match="leg_m must be finite and >= 0"):
        evaluate_round_trip(_cfg(), _trip(-1.0, 10.0, 0.80))
