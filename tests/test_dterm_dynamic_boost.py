import math
import pytest

from swarm_net.dterm_dynamic_boost import DtermBoostConfig, DtermDynamicBoost


def _default_cfg() -> DtermBoostConfig:
    return DtermBoostConfig(
        d_min=20.0,
        d_max=40.0,
        setpoint_thresh=100.0,
        gyro_thresh=50.0,
        smoothing_alpha=0.5,
    )


def test_rejects_invalid_config() -> None:
    with pytest.raises(ValueError):
        DtermDynamicBoost(
            DtermBoostConfig(
                d_min=20.0,
                d_max=10.0,
                setpoint_thresh=100.0,
                gyro_thresh=50.0,
                smoothing_alpha=0.5,
            )
        )
    with pytest.raises(ValueError):
        DtermDynamicBoost(
            DtermBoostConfig(
                d_min=math.nan,
                d_max=40.0,
                setpoint_thresh=100.0,
                gyro_thresh=50.0,
                smoothing_alpha=0.5,
            )
        )


def test_rejects_non_finite_update_inputs() -> None:
    boost = DtermDynamicBoost(_default_cfg())
    with pytest.raises(ValueError):
        boost.update(math.nan, 0.0)
    with pytest.raises(ValueError):
        boost.update(0.0, math.inf)


def test_scales_and_smooths_gain_on_activity() -> None:
    boost = DtermDynamicBoost(_default_cfg())
    assert boost.update(100.0, 0.0) == pytest.approx(30.0)
    assert boost.update(0.0, 50.0) == pytest.approx(35.0)
    boost.reset()
    assert boost.current_gain == pytest.approx(20.0)
