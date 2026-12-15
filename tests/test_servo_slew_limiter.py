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


def test_rate_residual_floor_rejects_at_or_below_1e_12() -> None:
    cfg = ServoSlewConfig(0.0, 10.0, 1.0, 1.0)

    def step_eps(eps: float) -> None:
        lim = ServoSlewLimiter(cfg, 0.0)
        lim.step(1.0 + eps, 1.0)

    s0 = ServoSlewLimiter(cfg, 0.0)
    r0 = s0.step(1.0, 1.0)
    assert r0.position == 1.0
    assert r0.rate_saturated is False
    assert r0.sat_duration_s == 0.0

    with pytest.raises(ValueError, match="rate residual must exceed 1e-12"):
        step_eps(9.999778782798783e-13)

    s_hi = ServoSlewLimiter(cfg, 0.0)
    r_hi = s_hi.step(1.0 + 9.999778782798785e-13, 1.0)
    assert r_hi.position == 1.0
    assert r_hi.rate_saturated is True
    assert r_hi.sat_duration_s == 1.0

    s_big = ServoSlewLimiter(cfg, 0.0)
    r_big = s_big.step(1.0 + 1e-11, 1.0)
    assert r_big.position == 1.0
    assert r_big.rate_saturated is True
    assert r_big.sat_duration_s == 1.0


def test_position_residual_floor_rejects_at_or_below_1e_12() -> None:
    cfg = ServoSlewConfig(0.0, 10.0, 1.0, 1.0)

    def step_eps(eps: float) -> None:
        lim = ServoSlewLimiter(cfg, 0.0)
        lim.step(10.0 + eps, 1.0)

    s0 = ServoSlewLimiter(cfg, 0.0)
    r0 = s0.step(10.0, 1.0)
    assert r0.position == 1.0
    assert r0.rate_saturated is True
    assert r0.pos_saturated is False
    assert r0.sat_duration_s == 1.0

    with pytest.raises(ValueError, match="position residual must exceed 1e-12"):
        step_eps(9.992007221626409e-13)

    s_hi = ServoSlewLimiter(cfg, 0.0)
    r_hi = s_hi.step(10.0 + 9.992007221626498e-13, 1.0)
    assert r_hi.position == 1.0
    assert r_hi.rate_saturated is True
    assert r_hi.pos_saturated is True
    assert r_hi.sat_duration_s == 1.0

    s_big = ServoSlewLimiter(cfg, 0.0)
    r_big = s_big.step(10.0 + 1e-11, 1.0)
    assert r_big.position == 1.0
    assert r_big.rate_saturated is True
    assert r_big.pos_saturated is True
    assert r_big.sat_duration_s == 1.0