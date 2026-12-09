import math
import pytest

from swarm_net.servo_slew_limiter import ServoSlewConfig, ServoSlewLimiter


def _cfg() -> ServoSlewConfig:
    return ServoSlewConfig(min_deflection=-15.0, max_deflection=20.0, max_pos_rate=10.0, max_neg_rate=5.0)


def test_rejects_invalid_configs_and_inputs() -> None:
    with pytest.raises(ValueError):
        ServoSlewConfig(min_deflection=10.0, max_deflection=5.0, max_pos_rate=10.0, max_neg_rate=5.0).validate()
    with pytest.raises(ValueError):
        ServoSlewConfig(min_deflection=-10.0, max_deflection=10.0, max_pos_rate=0.0, max_neg_rate=5.0).validate()
    lim = ServoSlewLimiter(_cfg(), 0.0)
    with pytest.raises(ValueError):
        lim.step(math.nan, 0.1)
    with pytest.raises(ValueError):
        lim.step(1.0, 0.0)


def test_asymmetric_slew_and_saturation_timer() -> None:
    lim = ServoSlewLimiter(_cfg(), 0.0)
    s1 = lim.step(15.0, 1.0)
    assert s1.position == pytest.approx(10.0)
    assert s1.rate_saturated and not s1.pos_saturated
    assert s1.sat_duration_s == pytest.approx(1.0)
    s2 = lim.step(0.0, 1.0)
    assert s2.position == pytest.approx(5.0)
    assert s2.rate_saturated
    assert s2.sat_duration_s == pytest.approx(2.0)
    s3 = lim.step(5.0, 0.5)
    assert not s3.rate_saturated and not s3.pos_saturated
    assert s3.sat_duration_s == 0.0


def test_position_clamp_and_pos_saturation() -> None:
    lim = ServoSlewLimiter(_cfg(), 18.0)
    s = lim.step(30.0, 1.0)
    assert s.position == pytest.approx(20.0)
    assert s.pos_saturated
    assert s.sat_duration_s == pytest.approx(1.0)
