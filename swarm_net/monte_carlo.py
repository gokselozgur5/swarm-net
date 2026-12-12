"""Deterministic Monte Carlo swarm reliability and packet-loss stress runner."""

from __future__ import annotations

from dataclasses import dataclass
import math
import random


@dataclass(frozen=True)
class MonteCarloConfig:
    """Configuration for a deterministic Monte Carlo reliability sweep."""

    num_trials: int = 100
    num_nodes: int = 8
    packet_loss_prob: float = 0.1
    steps_per_trial: int = 20
    quorum_ratio: float = 0.6
    seed: int = 42

    def __post_init__(self) -> None:
        if self.num_trials <= 0:
            raise ValueError("num_trials must be positive")
        if self.num_nodes <= 0:
            raise ValueError("num_nodes must be positive")
        if not 0.0 <= self.packet_loss_prob <= 1.0:
            raise ValueError("packet_loss_prob must be in [0.0, 1.0]")
        if self.steps_per_trial <= 0:
            raise ValueError("steps_per_trial must be positive")
        if not 0.0 < self.quorum_ratio <= 1.0:
            raise ValueError("quorum_ratio must be in (0.0, 1.0]")


@dataclass(frozen=True)
class TrialResult:
    """Outcome of a single deterministic Monte Carlo trial."""

    trial_index: int
    delivered_packets: int
    dropped_packets: int
    quorum_reached: bool


@dataclass(frozen=True)
class MonteCarloSummary:
    """Aggregated reliability metrics across all Monte Carlo trials."""

    config: MonteCarloConfig
    trials: tuple[TrialResult, ...]
    reliability_rate: float
    mean_delivery_rate: float


def _run_single_trial(trial_index: int, config: MonteCarloConfig, rng: random.Random) -> TrialResult:
    """Simulate one swarm packet-loss trial using the provided RNG."""
    delivered = 0
    dropped = 0
    quorum_steps = 0
    raw = config.num_nodes * config.quorum_ratio
    if math.ceil(raw) != math.ceil(raw - 1e-9):
        raise ValueError("quorum ratio must not sit inside the ceil epsilon")
    quorum_threshold = max(1, math.ceil(config.num_nodes * config.quorum_ratio - 1e-9))
    for _ in range(config.steps_per_trial):
        step_delivered = 0
        for _ in range(config.num_nodes):
            if rng.random() >= config.packet_loss_prob:
                delivered += 1
                step_delivered += 1
            else:
                dropped += 1
        if step_delivered >= quorum_threshold:
            quorum_steps += 1
    return TrialResult(
        trial_index=trial_index,
        delivered_packets=delivered,
        dropped_packets=dropped,
        quorum_reached=quorum_steps > config.steps_per_trial // 2,
    )


def run_monte_carlo(config: MonteCarloConfig) -> MonteCarloSummary:
    """Run a deterministic Monte Carlo swarm reliability stress sweep."""
    rng = random.Random(config.seed)
    trials = tuple(_run_single_trial(i, config, rng) for i in range(config.num_trials))
    quorum_hits = sum(1 for t in trials if t.quorum_reached)
    total_packets = config.num_trials * config.num_nodes * config.steps_per_trial
    total_delivered = sum(t.delivered_packets for t in trials)
    return MonteCarloSummary(
        config=config,
        trials=trials,
        reliability_rate=quorum_hits / config.num_trials,
        mean_delivery_rate=total_delivered / total_packets,
    )
