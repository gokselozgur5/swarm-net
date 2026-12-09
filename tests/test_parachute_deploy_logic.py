import math
import pytest

from swarm_net.parachute_deploy_logic import (
    ChuteDeployConfig,
    ChuteDeployState,
    step_parachute_deploy,
)


def _cfg() -> ChuteDeployConfig:
    return ChuteDeployConfig(
        freefall_accel_max_mps2=2.5,
        tumble_angle_rad=1.2,
        min_agl_m=20.0,
        arm_hysteresis_m=5.0,
        trigger_samples=3,
    )


def test_rejects_invalid_inputs() -> None:
    s = ChuteDeployState()
    bad = ChuteDeployConfig(2.5, 1.2, 20.0, 5.0, 0)
    with pytest.raises(ValueError, match="trigger_samples"):
        step_parachute_deploy(s, bad, 9.8, 0.1, 30.0)
    with pytest.raises(ValueError, match="accel_mag_mps2"):
        step_parachute_deploy(s, _cfg(), math.nan, 0.1, 30.0)
    with pytest.raises(ValueError, match="agl_m"):
        step_parachute_deploy(s, _cfg(), 9.8, 0.1, math.inf)


def test_arming_hysteresis_and_disarm() -> None:
    s = ChuteDeployState()
    c = _cfg()
    assert not step_parachute_deploy(s, c, 1.0, 0.0, 22.0)
    assert not s.armed
    assert not step_parachute_deploy(s, c, 1.0, 0.0, 25.0)
    assert s.armed and s.fault_samples == 1
    assert not step_parachute_deploy(s, c, 1.0, 0.0, 19.0)
    assert not s.armed and s.fault_samples == 0


def test_persistence_and_deploy_latch() -> None:
    s = ChuteDeployState()
    c = _cfg()
    assert not step_parachute_deploy(s, c, 1.0, 0.0, 30.0)
    assert not step_parachute_deploy(s, c, 9.8, 0.1, 30.0)
    assert s.fault_samples == 0
    assert not step_parachute_deploy(s, c, 9.8, 1.3, 30.0)
    assert not step_parachute_deploy(s, c, 9.8, 1.3, 30.0)
    assert step_parachute_deploy(s, c, 9.8, 1.3, 30.0)
    assert step_parachute_deploy(s, c, 9.8, 0.0, 5.0)
