import math
import pytest

from swarm_net.dead_reckoning_2d import DeadReckoning2D, DeadReckoningConfig


def test_rejects_invalid_config_and_inputs() -> None:
    with pytest.raises(ValueError):
        DeadReckoning2D(0.0, 0.0, DeadReckoningConfig(initial_uncertainty_m=1.0, drift_rate_mps=-0.1))
    dr = DeadReckoning2D(0.0, 0.0, DeadReckoningConfig(initial_uncertainty_m=2.0, drift_rate_mps=0.5))
    with pytest.raises(ValueError):
        dr.step(10.0, 0.0, 0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        dr.step(math.nan, 0.0, 0.0, 0.0, 1.0)


def test_integrates_airspeed_wind_and_resets_on_fix() -> None:
    cfg = DeadReckoningConfig(initial_uncertainty_m=1.5, drift_rate_mps=0.5)
    dr = DeadReckoning2D(10.0, 20.0, cfg)
    s1 = dr.step(10.0, 0.0, 2.0, -3.0, 2.0)
    assert math.isclose(s1.x_m, 34.0, abs_tol=1e-9)
    assert math.isclose(s1.y_m, 14.0, abs_tol=1e-9)
    assert math.isclose(s1.uncertainty_m, 2.5, abs_tol=1e-9)
    assert math.isclose(s1.elapsed_s, 2.0, abs_tol=1e-9)
    s2 = dr.reset_fix(50.0, 60.0, 0.8)
    assert s2.x_m == 50.0 and s2.y_m == 60.0 and s2.uncertainty_m == 0.8 and s2.elapsed_s == 0.0
