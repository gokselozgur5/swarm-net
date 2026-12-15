"""Unit tests for innovation-based adaptive EKF noise scaling."""

import math
import pytest

from swarm_net.adaptive_ekf_noise import (
    AdaptiveNoiseConfig,
    AdaptiveNoiseState,
    compute_nis,
    update_adaptive_noise,
    validate_config,
)


def test_validate_config_rejects_invalid() -> None:
    validate_config(AdaptiveNoiseConfig())
    with pytest.raises(ValueError):
        validate_config(AdaptiveNoiseConfig(alpha=0.0))
    with pytest.raises(ValueError):
        validate_config(AdaptiveNoiseConfig(min_scale=-0.5))
    with pytest.raises(ValueError):
        validate_config(AdaptiveNoiseConfig(min_scale=2.0, max_scale=1.0))
    with pytest.raises(ValueError):
        validate_config(AdaptiveNoiseConfig(nominal_nis=math.nan))


def test_compute_nis_and_guards() -> None:
    assert compute_nis([], []) is None
    assert compute_nis([1.0], [1.0, 2.0]) is None
    assert compute_nis([1.0], [0.0]) is None
    assert compute_nis([math.nan], [1.0]) is None
    nis = compute_nis([2.0, 1.0], [4.0, 1.0])
    assert nis is not None
    assert abs(nis - 1.0) < 1e-12


def test_compute_nis_reports_equal_terms() -> None:
    assert compute_nis((1.0,) * 10, (10.0,) * 10) == 0.1
    assert compute_nis((3.7,) * 10, (3.7,) * 10) == 3.7
    assert compute_nis((1.0,), (10.0,)) == 0.1
    assert compute_nis((1.0, 1.0), (10.0, 5.0)) == 0.15000000000000002
    assert compute_nis((), ()) is None


def test_update_adaptive_noise_scales_and_clamps() -> None:
    cfg = AdaptiveNoiseConfig()
    state = AdaptiveNoiseState()
    with pytest.raises(ValueError):
        update_adaptive_noise(state, cfg, -1.0)
    with pytest.raises(ValueError):
        update_adaptive_noise(state, cfg, math.inf)
    for _ in range(30):
        q_scale, r_scale = update_adaptive_noise(state, cfg, 100.0)
    assert r_scale == cfg.max_scale
    assert 1.0 < q_scale <= cfg.max_scale


def test_equal_nis_stays_exact() -> None:
    cfg = AdaptiveNoiseConfig(alpha=0.3)
    state = AdaptiveNoiseState(ema_nis=0.1)
    for _ in range(10):
        update_adaptive_noise(state, cfg, 0.1)
    assert state.ema_nis == 0.1

    state = AdaptiveNoiseState(ema_nis=0.5)
    for _ in range(10):
        update_adaptive_noise(state, cfg, 0.5)
    assert state.ema_nis == 0.5

    state = AdaptiveNoiseState(ema_nis=1.0)
    update_adaptive_noise(state, cfg, 1.0)
    assert state.ema_nis == 1.0

    state = AdaptiveNoiseState(ema_nis=0.1)
    update_adaptive_noise(state, cfg, 0.2)
    assert state.ema_nis == 0.13
