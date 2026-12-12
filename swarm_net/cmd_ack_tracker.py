"""Reliable UAV command-acknowledgement timeout and retry tracker."""

from __future__ import annotations

from dataclasses import dataclass, field
import math


@dataclass(frozen=True)
class CmdAckConfig:
    """Configuration for :class:`CmdAckTracker`."""

    retry_timeout_s: float
    max_retries: int


@dataclass
class PollOutcome:
    """Result of polling :class:`CmdAckTracker` at a given timestamp."""

    due_retries: list[int] = field(default_factory=list)
    failed: list[int] = field(default_factory=list)


@dataclass
class _PendingCmd:
    last_sent_s: float
    retries_used: int = 0


class CmdAckTracker:
    """Tracks pending UAV command IDs, retry schedules, and max-retry failures."""

    def __init__(self, config: CmdAckConfig) -> None:
        if not math.isfinite(config.retry_timeout_s) or config.retry_timeout_s <= 0.0:
            raise ValueError("retry_timeout_s must be finite and positive")
        if config.max_retries < 1:
            raise ValueError("max_retries must be at least 1")
        self._config = config
        self._pending: dict[int, _PendingCmd] = {}

    def pending_count(self) -> int:
        """Return the number of commands currently awaiting acknowledgement."""
        return len(self._pending)

    def register(self, cmd_id: int, now_s: float) -> bool:
        """Register a newly sent command ID at ``now_s``."""
        if not math.isfinite(now_s):
            return False
        self._pending[cmd_id] = _PendingCmd(last_sent_s=now_s)
        return True

    def ack(self, cmd_id: int) -> bool:
        """Mark ``cmd_id`` as acknowledged and remove it from tracking."""
        return self._pending.pop(cmd_id, None) is not None

    def poll(self, now_s: float) -> PollOutcome:
        """Advance the tracker to ``now_s``, returning due retries and failed IDs."""
        if not math.isfinite(now_s):
            raise ValueError("now_s must be finite")
        outcome = PollOutcome()
        for cmd_id in list(self._pending):
            entry = self._pending[cmd_id]
            if now_s - entry.last_sent_s < self._config.retry_timeout_s:
                continue
            if entry.retries_used < self._config.max_retries:
                entry.retries_used += 1
                entry.last_sent_s = now_s
                outcome.due_retries.append(cmd_id)
            else:
                del self._pending[cmd_id]
                outcome.failed.append(cmd_id)
        return outcome
