from __future__ import annotations

import math

import pytest

from swarm_net.vio_fusion import ImuDelta, VioConfig, VioFusionFilter, VioSample


def test_stationary_zero_flow_keeps_pose_constant() -> None:
    filt = VioFusionFilter()
    zero_vio = VioSample(delta_pos=(0.0, 0.0, 0.0), dt=0.1, confidence=1.0)
    zero_imu = ImuDelta(delta_pos=(0.0, 0.0, 0.0), velocity=(0.0, 0.0, 0.0), dt=0.1)
    for _ in range(10):
        state = filt.update(zero_vio, zero_imu)
    assert state.position == (0.0, 0.0, 0.0)
    assert state.scale == 1.0
    assert state.drift_bias == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("bad_dt", [0.0, -0.05, math.nan, math.inf, -math.inf])
def test_zero_or_invalid_dt_guard_leaves_state_unchanged(bad_dt: float) -> None:
    filt = VioFusionFilter()
    valid_vio = VioSample(delta_pos=(1.0, 0.0, 0.0), dt=0.1, confidence=1.0)
    valid_imu = ImuDelta(delta_pos=(1.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=0.1)
    before = filt.update(valid_vio, valid_imu)

    after_vio = filt.update(VioSample(delta_pos=(5.0, 5.0, 5.0), dt=bad_dt), valid_imu)
    assert after_vio == before

    after_imu = filt.update(valid_vio, ImuDelta(delta_pos=(5.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=bad_dt))
    assert after_imu == before


@pytest.mark.parametrize("bad_conf", [0.0, -0.5, math.nan, math.inf])
def test_non_positive_or_non_finite_confidence_is_ignored(bad_conf: float) -> None:
    filt = VioFusionFilter()
    before = filt.state()
    state = filt.update(
        VioSample(delta_pos=(1.0, 2.0, 3.0), dt=0.1, confidence=bad_conf),
        ImuDelta(delta_pos=(1.0, 2.0, 3.0), velocity=(1.0, 0.0, 0.0), dt=0.1),
    )
    assert state == before
