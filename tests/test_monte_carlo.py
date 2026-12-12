"""Unit tests for deterministic Monte Carlo swarm reliability runner."""

import pytest

from swarm_net.monte_carlo import MonteCarloConfig, _run_single_trial, run_monte_carlo


def test_monte_carlo_is_deterministic() -> None:
    cfg = MonteCarloConfig(num_trials=25, num_nodes=6, packet_loss_prob=0.2, seed=99)
    first = run_monte_carlo(cfg)
    second = run_monte_carlo(cfg)
    assert first == second
    assert len(first.trials) == 25


def test_zero_and_full_packet_loss_bounds() -> None:
    zero_loss = run_monte_carlo(MonteCarloConfig(num_trials=10, packet_loss_prob=0.0))
    full_loss = run_monte_carlo(MonteCarloConfig(num_trials=10, packet_loss_prob=1.0))
    assert zero_loss.reliability_rate == 1.0
    assert zero_loss.mean_delivery_rate == 1.0
    assert full_loss.reliability_rate == 0.0
    assert full_loss.mean_delivery_rate == 0.0


def test_higher_packet_loss_reduces_delivery() -> None:
    low = run_monte_carlo(MonteCarloConfig(num_trials=40, packet_loss_prob=0.05, seed=7))
    high = run_monte_carlo(MonteCarloConfig(num_trials=40, packet_loss_prob=0.65, seed=7))
    assert low.mean_delivery_rate > high.mean_delivery_rate
    assert low.reliability_rate >= high.reliability_rate


@pytest.mark.parametrize(
    "kwargs",
    [
        {"num_trials": 0},
        {"num_nodes": 0},
        {"packet_loss_prob": -0.1},
        {"packet_loss_prob": 1.1},
        {"steps_per_trial": 0},
        {"quorum_ratio": 0.0},
    ],
)
def test_config_validation_rejects_invalid_values(kwargs: dict[str, float | int]) -> None:
    with pytest.raises(ValueError):
        MonteCarloConfig(**kwargs)


class _FixedStepDeliveryRng:
    """Delivers an exact number of packets per step when packet_loss_prob=0.5."""

    def __init__(self, num_nodes: int, deliver_per_step: int) -> None:
        self._num_nodes = num_nodes
        self._deliver_per_step = deliver_per_step
        self._step_pos = 0

    def random(self) -> float:
        pos = self._step_pos
        self._step_pos = (pos + 1) % self._num_nodes
        return 0.9 if pos < self._deliver_per_step else 0.0


@pytest.mark.parametrize(
    ("num_nodes", "quorum_ratio", "expected_threshold"),
    [
        (8, 0.6, 5),
        (25, 0.28, 7),
        (10, 0.75, 8),
    ],
)
def test_quorum_threshold_rounds_up_without_float_overshoot(
    num_nodes: int,
    quorum_ratio: float,
    expected_threshold: int,
) -> None:
    cfg = MonteCarloConfig(
        num_trials=1,
        num_nodes=num_nodes,
        packet_loss_prob=0.5,
        steps_per_trial=3,
        quorum_ratio=quorum_ratio,
    )
    below = _run_single_trial(0, cfg, _FixedStepDeliveryRng(num_nodes, expected_threshold - 1))
    at_threshold = _run_single_trial(0, cfg, _FixedStepDeliveryRng(num_nodes, expected_threshold))
    assert below.quorum_reached is False
    assert at_threshold.quorum_reached is True


def _high_loss_summary(quorum_ratio: float):
    return run_monte_carlo(
        MonteCarloConfig(
            num_trials=30,
            num_nodes=8,
            packet_loss_prob=0.9,
            steps_per_trial=20,
            quorum_ratio=quorum_ratio,
            seed=42,
        )
    )


def test_measured_quorum_ratios_keep_reliability() -> None:
    assert _high_loss_summary(0.25).reliability_rate == 0.0
    assert _high_loss_summary(0.125).reliability_rate == pytest.approx(0.5666666666666667)


def test_quorum_ratio_inside_ceil_epsilon_is_rejected() -> None:
    with pytest.raises(ValueError, match="quorum ratio must not sit inside the ceil epsilon"):
        _high_loss_summary(0.1250000001)
