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


@pytest.mark.parametrize("bad_val", [math.nan, math.inf, -math.inf])
def test_non_finite_vector_components_are_rejected(bad_val: float) -> None:
    filt = VioFusionFilter()
    before = filt.update(
        VioSample(delta_pos=(0.5, 0.0, 0.0), dt=0.1),
        ImuDelta(delta_pos=(0.5, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=0.1),
    )
    assert filt.update(VioSample(delta_pos=(bad_val, 0.0, 0.0), dt=0.1), ImuDelta((0.5, 0.0, 0.0), (1.0, 0.0, 0.0), 0.1)) == before
    assert filt.update(VioSample(delta_pos=(0.5, 0.0, 0.0), dt=0.1), ImuDelta((0.0, bad_val, 0.0), (1.0, 0.0, 0.0), 0.1)) == before
    assert filt.update(VioSample(delta_pos=(0.5, 0.0, 0.0), dt=0.1), ImuDelta((0.5, 0.0, 0.0), (0.0, 0.0, bad_val), 0.1)) == before


def test_scale_is_clamped_and_outlier_spike_bounds_drift() -> None:
    cfg = VioConfig(scale_alpha=0.5, drift_alpha=0.1, min_scale=0.2, max_scale=5.0)
    filt = VioFusionFilter(cfg)
    for _ in range(20):
        filt.update(
            VioSample(delta_pos=(1.0, 0.0, 0.0), dt=0.1, confidence=1.0),
            ImuDelta(delta_pos=(1.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=0.1),
        )
    pre_spike = filt.state()
    post_spike = filt.update(
        VioSample(delta_pos=(1000.0, 0.0, 0.0), dt=0.1, confidence=0.05),
        ImuDelta(delta_pos=(1.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=0.1),
    )
    assert cfg.min_scale <= post_spike.scale <= cfg.max_scale
    assert abs(post_spike.scale - pre_spike.scale) < 0.05
    assert all(math.isfinite(c) for c in post_spike.position)
    assert all(math.isfinite(c) for c in post_spike.drift_bias)
