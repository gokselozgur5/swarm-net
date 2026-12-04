"""Deterministic Monte Carlo swarm reliability and packet-loss stress runner."""

from __future__ import annotations

from dataclasses import dataclass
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
