import math
import pytest

from swarm_net.rth_energy_corridor import RthCorridorConfig, evaluate_rth_corridor


def _default_cfg() -> RthCorridorConfig:
    return RthCorridorConfig(
        cruise_airspeed_mps=15.0,
        power_draw_watts=180.0,
        reserve_fraction=0.2,
    )


def test_nominal_safe_corridor() -> None:
    est = evaluate_rth_corridor(_default_cfg(), 1500.0, 0.0, 100.0)
    assert not est.must_rth
    assert est.rth_groundspeed_mps == pytest.approx(15.0)
    assert est.rth_energy_wh == pytest.approx(5.0)
    assert est.reserve_wh == pytest.approx(20.0)
    assert est.energy_margin_wh == pytest.approx(75.0)
    assert est.point_of_no_return_m > 1500.0


def test_headwind_triggers_mandatory_rth() -> None:
    est = evaluate_rth_corridor(_default_cfg(), 3600.0, 10.0, 40.0)
    assert est.must_rth
    assert est.rth_groundspeed_mps == pytest.approx(5.0)
    assert est.energy_margin_wh <= 0.0


def test_rejects_unflyable_headwind() -> None:
    with pytest.raises(ValueError, match="unflyable"):
        evaluate_rth_corridor(_default_cfg(), 500.0, 15.0, 50.0)


@pytest.mark.parametrize(
    "distance,headwind,energy",
    [
        (math.nan, 0.0, 50.0),
        (500.0, math.inf, 50.0),
        (-1.0, 0.0, 50.0),
        (500.0, 0.0, -5.0),
    ],
)
def test_rejects_invalid_inputs(distance: float, headwind: float, energy: float) -> None:
    with pytest.raises(ValueError):
        evaluate_rth_corridor(_default_cfg(), distance, headwind, energy)
