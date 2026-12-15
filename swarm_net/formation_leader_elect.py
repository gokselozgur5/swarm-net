"""Deterministic weighted formation leader election."""

from dataclasses import dataclass
import math
from typing import Iterable, Optional


@dataclass(frozen=True)
class LeaderCandidate:
    """Candidate node metrics for leader election."""

    node_id: int
    health: float
    battery: float
    link_quality: float


@dataclass(frozen=True)
class ElectionWeights:
    """Weights applied to each candidate metric."""

    health: float = 0.4
    battery: float = 0.35
    link_quality: float = 0.25


@dataclass(frozen=True)
class ElectionResult:
    """Result of a formation leader election."""

    leader_id: int
    score: float


def is_valid_candidate(candidate: LeaderCandidate) -> bool:
    """Return True if all candidate metrics are finite and within [0.0, 1.0]."""
    return all(
        math.isfinite(v) and 0.0 <= v <= 1.0
        for v in (candidate.health, candidate.battery, candidate.link_quality)
    )


def elect_formation_leader(
    candidates: Iterable[LeaderCandidate],
    weights: ElectionWeights = ElectionWeights(),
) -> Optional[ElectionResult]:
    """Elect the leader with highest weighted score and lowest node_id tie-break."""
    if not all(math.isfinite(w) for w in (weights.health, weights.battery, weights.link_quality)):
        return None
    best: Optional[ElectionResult] = None
    for c in candidates:
        if not is_valid_candidate(c):
            continue
        score = c.health * weights.health + c.battery * weights.battery + c.link_quality * weights.link_quality
        if (
            best is not None
            and score <= best.score
            and 0.0 < abs(score - best.score) <= 1e-12
            and c.node_id < best.leader_id
        ):
            raise ValueError("score gap must exceed 1e-12")
        if best is None or score > best.score or (abs(score - best.score) <= 1e-12 and c.node_id < best.leader_id):
            best = ElectionResult(leader_id=c.node_id, score=score)
    return best
