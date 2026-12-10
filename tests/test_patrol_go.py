"""Unit tests for patrol_go."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_go import GoInput, patrol_go


def _cfg() -> BatteryGateConfig:
    return BatteryGateConfig(min_reserve_soc=0.20, emergency_soc=0.10, soc_per_meter=0.001)


def _go(x: float, tx: float, hx: float, hy: float, speed: float, radius: float, soc: float) -> GoInput:
    return GoInput(
        x_m=x,
        y_m=0.0,
        target_x_m=tx,
        target_y_m=0.0,
        home_x_m=hx,
        home_y_m=hy,
        speed_mps=speed,
        dt_s=1.0,
        radius_m=radius,
        current_soc=soc,
        headwind_factor=1.0,
    )


def test_continue_steps_from_the_current_pose() -> None:
    out = patrol_go(_cfg(), _go(0.0, 10.0, 0.0, 0.0, 5.0, 1.0, 0.80))
    assert out.decision == PatrolBatteryDecision.CONTINUE_PATROL
    assert out.x_m == pytest.approx(5.0, abs=1e-12)
    assert out.captured is False
    assert out.eta_s == pytest.approx(1.0, abs=1e-12)


def test_return_to_charge_does_not_move() -> None:
    out = patrol_go(_cfg(), _go(0.0, 100.0, 0.0, 50.0, 5.0, 1.0, 0.30))
    assert out.decision == PatrolBatteryDecision.RETURN_TO_CHARGE
    assert out.x_m == 0.0
    assert out.eta_s == 0.0
    assert out.distance_m == pytest.approx(100.0, abs=1e-12)
