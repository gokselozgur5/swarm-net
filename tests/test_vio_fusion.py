import pytest

from swarm_net.vio_fusion import ImuDelta, VioConfig, VioFusionFilter, VioSample


def test_scale_converges_to_true_metric_factor() -> None:
    filt = VioFusionFilter(VioConfig(scale_alpha=0.3, drift_alpha=0.0))
    for _ in range(30):
        vio = VioSample(delta_pos=(0.5, 0.0, 0.0), dt=0.1, confidence=1.0)
        imu = ImuDelta(delta_pos=(1.0, 0.0, 0.0), velocity=(10.0, 0.0, 0.0), dt=0.1)
        state = filt.update(vio, imu)
    assert state.scale == pytest.approx(2.0, abs=0.05)


def test_drift_bias_compensates_constant_visual_drift() -> None:
    filt = VioFusionFilter(VioConfig(scale_alpha=0.0, drift_alpha=0.35))
    for _ in range(35):
        vio = VioSample(delta_pos=(1.05, 0.0, 0.0), dt=0.1, confidence=1.0)
        imu = ImuDelta(delta_pos=(1.0, 0.0, 0.0), velocity=(10.0, 0.0, 0.0), dt=0.1)
        state = filt.update(vio, imu)
    assert state.drift_bias[0] == pytest.approx(0.5, abs=0.05)


def test_invalid_dt_or_zero_confidence_is_ignored() -> None:
    filt = VioFusionFilter()
    s0 = filt.state()
    s1 = filt.update(
        VioSample(delta_pos=(1.0, 0.0, 0.0), dt=0.0, confidence=1.0),
        ImuDelta(delta_pos=(1.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=0.1),
    )
    s2 = filt.update(
        VioSample(delta_pos=(1.0, 0.0, 0.0), dt=0.1, confidence=0.0),
        ImuDelta(delta_pos=(1.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=0.1),
    )
    assert s1 == s0
    assert s2 == s0


def test_reset_restores_initial_state() -> None:
    filt = VioFusionFilter()
    filt.update(
        VioSample(delta_pos=(0.5, 0.0, 0.0), dt=0.1, confidence=1.0),
        ImuDelta(delta_pos=(1.0, 0.0, 0.0), velocity=(10.0, 0.0, 0.0), dt=0.1),
    )
    filt.reset()
    state = filt.state()
    assert state.position == (0.0, 0.0, 0.0)
    assert state.scale == 1.0
    assert state.drift_bias == (0.0, 0.0, 0.0)


def test_non_finite_inputs_are_ignored() -> None:
    filt = VioFusionFilter()
    s0 = filt.state()
    nan = float("nan")
    inf = float("inf")
    assert filt.update(
        VioSample(delta_pos=(nan, 0.0, 0.0), dt=0.1, confidence=1.0),
        ImuDelta(delta_pos=(1.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=0.1),
    ) == s0
    assert filt.update(
        VioSample(delta_pos=(1.0, 0.0, 0.0), dt=inf, confidence=1.0),
        ImuDelta(delta_pos=(1.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=0.1),
    ) == s0
    assert filt.update(
        VioSample(delta_pos=(1.0, 0.0, 0.0), dt=0.1, confidence=nan),
        ImuDelta(delta_pos=(1.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=0.1),
    ) == s0


def test_non_finite_min_speed_raises_and_finite_scale_holds() -> None:
    vio = VioSample(delta_pos=(1.0, 0.0, 0.0), dt=1.0, confidence=1.0)
    imu = ImuDelta(delta_pos=(2.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=1.0)
    with pytest.raises(ValueError):
        VioFusionFilter(VioConfig(min_speed=float("nan"))).update(vio, imu)
    state = VioFusionFilter(VioConfig(min_speed=0.05)).update(vio, imu)
    assert state.scale == 1.15


def test_non_finite_max_scale_raises_and_default_scale_holds() -> None:
    vio = VioSample(delta_pos=(1.0, 0.0, 0.0), dt=1.0, confidence=1.0)
    imu = ImuDelta(delta_pos=(2.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=1.0)
    with pytest.raises(ValueError):
        VioFusionFilter(VioConfig(max_scale=float("nan"))).update(vio, imu)
    state = VioFusionFilter().update(vio, imu)
    assert state.scale == 1.15


def test_non_finite_min_scale_raises_and_default_scale_holds() -> None:
    vio = VioSample(delta_pos=(1.0, 0.0, 0.0), dt=1.0, confidence=1.0)
    imu = ImuDelta(delta_pos=(2.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=1.0)
    with pytest.raises(ValueError):
        VioFusionFilter(VioConfig(min_scale=float("nan"))).update(vio, imu)
    state = VioFusionFilter().update(vio, imu)
    assert state.scale == 1.15


def test_non_finite_scale_alpha_raises_and_default_scale_holds() -> None:
    vio = VioSample(delta_pos=(1.0, 0.0, 0.0), dt=1.0, confidence=1.0)
    imu = ImuDelta(delta_pos=(2.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=1.0)
    with pytest.raises(ValueError):
        VioFusionFilter(VioConfig(scale_alpha=float("nan"))).update(vio, imu)
    state = VioFusionFilter().update(vio, imu)
    assert state.scale == 1.15


def test_visual_displacement_at_or_below_floor_rejected_when_speed_sufficient() -> None:
    imu = ImuDelta(delta_pos=(1.0, 0.0, 0.0), velocity=(0.05, 0.0, 0.0), dt=0.1)

    state = VioFusionFilter().update(
        VioSample((0.0, 0.0, 0.0), 0.1, 1.0), imu
    )
    assert state.scale == 1.0
    assert state.position == (0.1, 0.0, 0.0)

    with pytest.raises(ValueError, match="visual displacement must exceed 1e-6"):
        VioFusionFilter().update(VioSample((1e-6, 0.0, 0.0), 0.1, 1.0), imu)

    state = VioFusionFilter().update(
        VioSample((1.000001e-6, 0.0, 0.0), 0.1, 1.0), imu
    )
    assert state.scale == 2.35
    assert state.position == (0.10000211500211499, 0.0, 0.0)

    state = VioFusionFilter().update(VioSample((1e-5, 0.0, 0.0), 0.1, 1.0), imu)
    assert state.scale == 2.35
    assert state.position == (0.10002115, 0.0, 0.0)


def test_non_finite_drift_alpha_raises_and_default_position_holds() -> None:
    vio = VioSample(delta_pos=(1.0, 0.0, 0.0), dt=1.0, confidence=1.0)
    imu = ImuDelta(delta_pos=(2.0, 0.0, 0.0), velocity=(1.0, 0.0, 0.0), dt=1.0)
    with pytest.raises(ValueError):
        VioFusionFilter(VioConfig(drift_alpha=float("nan"))).update(vio, imu)
    state = VioFusionFilter().update(vio, imu)
    assert state.position[0] == 1.2349999999999999
