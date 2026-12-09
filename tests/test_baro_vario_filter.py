import math
import pytest

from swarm_net.baro_vario_filter import BaroVarioConfig, BaroVarioFilter, BaroVarioState


def test_invalid_config_and_guards() -> None:
    with pytest.raises(ValueError):
        BaroVarioConfig(kp=0.0)
    f = BaroVarioFilter()
    with pytest.raises(ValueError):
        f.update(math.nan, 0.0, 0.02)
    with pytest.raises(ValueError):
        f.update(100.0, math.inf, 0.02)
    with pytest.raises(ValueError):
        f.update(100.0, 0.0, 0.0)


def test_steady_climb_and_reset() -> None:
    f = BaroVarioFilter()
    dt = 0.02
    for i in range(500):
        f.update(100.0 + 2.0 * i * dt, 0.0, dt)
    s = f.state()
    assert abs(s.climb_rate_mps - 2.0) < 0.15
    assert abs(s.altitude_m - 119.96) < 0.25
    f.reset()
    assert f.state() == BaroVarioState(0.0, 0.0, 0.0)
