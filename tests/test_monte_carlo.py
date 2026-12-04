"""Unit tests for deterministic Monte Carlo swarm reliability runner."""

import pytest

from swarm_net.monte_carlo import MonteCarloConfig, run_monte_carlo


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
