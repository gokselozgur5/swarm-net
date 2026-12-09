from dataclasses import dataclass
import math
from typing import Dict, Optional


@dataclass(frozen=True)
class QuorumStatus:
    latched: Optional[bool]
    yes_weight: float
    no_weight: float
    active_voters: int


class QuorumVoteLatch:
    """Weighted Byzantine-tolerant quorum evaluator with deduplication and expiry latch."""

    def __init__(self, quorum_ratio: float, total_weight: float, expiry_window_s: float) -> None:
        if not math.isfinite(quorum_ratio) or quorum_ratio <= 0.5 or quorum_ratio > 1.0:
            raise ValueError("quorum_ratio must be finite and in (0.5, 1.0]")
        if not math.isfinite(total_weight) or total_weight <= 0.0:
            raise ValueError("total_weight must be finite and > 0")
        if not math.isfinite(expiry_window_s) or expiry_window_s <= 0.0:
            raise ValueError("expiry_window_s must be finite and > 0")
        self._threshold = quorum_ratio * total_weight
        self._expiry_window_s = expiry_window_s
        self._votes: Dict[str, tuple[bool, float, float]] = {}
        self._latched: Optional[bool] = None

    def cast_vote(self, voter_id: str, choice: bool, weight: float, timestamp_s: float) -> QuorumStatus:
        if not voter_id or not voter_id.strip():
            raise ValueError("voter_id must be non-empty")
        if not math.isfinite(weight) or weight <= 0.0:
            raise ValueError("weight must be finite and > 0")
        if not math.isfinite(timestamp_s) or timestamp_s < 0.0:
            raise ValueError("timestamp_s must be finite and >= 0")
        if self._latched is not None:
            return self.status()
        cutoff = timestamp_s - self._expiry_window_s
        self._votes = {k: v for k, v in self._votes.items() if v[2] >= cutoff}
        existing = self._votes.get(voter_id)
        if existing is None or existing[2] <= timestamp_s:
            self._votes[voter_id] = (choice, weight, timestamp_s)
        s = self.status()
        if s.yes_weight >= self._threshold:
            self._latched = True
        elif s.no_weight >= self._threshold:
            self._latched = False
        return self.status()

    def status(self) -> QuorumStatus:
        yes_w = sum(w for c, w, _ in self._votes.values() if c)
        no_w = sum(w for c, w, _ in self._votes.values() if not c)
        return QuorumStatus(self._latched, yes_w, no_w, len(self._votes))
