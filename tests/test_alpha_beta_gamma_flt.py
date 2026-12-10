import math
import pytest

from swarm_net.alpha_beta_gamma_flt import AbgConfig, AbgState, AlphaBetaGammaFlt


def test_rejects_invalid_gains_and_non_finite_init() -> None:
    with pytest.raises(ValueError):
        AlphaBetaGammaFlt(AbgConfig(alpha=0.0, beta=0.1, gamma=0.01))
    with pytest.raises(ValueError):
        AlphaBetaGammaFlt(AbgConfig(alpha=0.5, beta=0.1, gamma=math.nan))
    with pytest.raises(ValueError):
        AlphaBetaGammaFlt(AbgConfig(alpha=0.5, beta=0.2, gamma=0.05), AbgState(pos=math.inf))


def test_rejects_bad_dt_and_measurement() -> None:
    flt = AlphaBetaGammaFlt(AbgConfig(alpha=0.5, beta=0.2, gamma=0.05))
    with pytest.raises(ValueError):
        flt.predict(0.0)
    with pytest.raises(ValueError):
        flt.predict(math.nan)
    with pytest.raises(ValueError):
        flt.update(-math.inf, 1.0)


def test_tracks_constant_acceleration_with_residual() -> None:
    flt = AlphaBetaGammaFlt(AbgConfig(alpha=0.5, beta=0.4, gamma=0.1))
    dt = 0.5
    last_res = math.inf
    for k in range(1, 26):
        t = k * dt
        meas = 0.5 * 2.0 * t * t
        upd = flt.update(meas, dt)
        last_res = abs(upd.residual)
    assert last_res < 0.5
    assert abs(flt.state.acc - 2.0) < 0.5
