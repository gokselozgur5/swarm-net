"""Unit tests for relay_pid_autotuner."""

import math
import pytest

from swarm_net.relay_pid_autotuner import (
    PidGains,
    RelayConfig,
    TuningRule,
    autotune_relay,
    synthesize_gains,
)


def _sine_samples(amp: float, period: float, cycles: int):
    return [
        (i * period / 40.0, amp * math.sin(2.0 * math.pi * (i * period / 40.0) / period))
        for i in range(cycles * 40 + 1)
    ]


def test_zn_and_tl_synthesis_from_sine():
    samples = _sine_samples(0.5, 2.0, 4)
    cfg = RelayConfig(relay_amplitude=1.0, hysteresis=0.05, min_cycles=3)
    zn = autotune_relay(samples, cfg)
    assert abs(zn.tu - 2.0) < 0.05
    assert abs(zn.ku - 8.0 / math.pi) < 0.05
    assert abs(zn.kp - 0.6 * zn.ku) < 1e-9

    tl = autotune_relay(
        samples,
        RelayConfig(relay_amplitude=1.0, hysteresis=0.05, min_cycles=3, rule=TuningRule.TYREUS_LUYBEN),
    )
    assert abs(tl.kp - tl.ku / 2.2) < 1e-9


def test_rejects_invalid_config_and_short_data():
    with pytest.raises(ValueError):
        autotune_relay([], RelayConfig(relay_amplitude=math.nan))
    with pytest.raises(ValueError):
        autotune_relay(_sine_samples(0.5, 2.0, 1), RelayConfig(relay_amplitude=1.0, min_cycles=3))


_SHORT_SQUARE = [(0.0, 1.0), (1.0, -1.0), (2.0, 1.0)]
_LONG_SQUARE = [
    (0.0, 1.0),
    (1.0, -1.0),
    (2.0, 1.0),
    (3.0, -1.0),
    (4.0, 1.0),
    (5.0, -1.0),
    (6.0, 1.0),
]


def test_nan_min_cycles_rejected_and_long_sample_locks_gains():
    with pytest.raises(ValueError):
        autotune_relay(
            _SHORT_SQUARE,
            RelayConfig(relay_amplitude=1.0, min_cycles=float("nan")),
        )
    gains = autotune_relay(_LONG_SQUARE, RelayConfig(relay_amplitude=1.0, min_cycles=3))
    assert gains.ku == 1.2732395447351628
    assert gains.tu == 2.0


def test_synthesize_gains_rejects_non_finite_ultimate():
    assert synthesize_gains(1.0, 1.0, TuningRule.ZIEGLER_NICHOLS) == PidGains(
        kp=0.6, ki=1.2, kd=0.075, ku=1.0, tu=1.0
    )
    with pytest.raises(ValueError):
        synthesize_gains(float("nan"), 1.0, TuningRule.ZIEGLER_NICHOLS)
    with pytest.raises(ValueError):
        synthesize_gains(1.0, float("nan"), TuningRule.ZIEGLER_NICHOLS)
