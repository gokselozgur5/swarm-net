"""Earliest-Deadline-First (EDF) real-time periodic task scheduler."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class EdfTask:
    """Periodic real-time task descriptor for EDF analysis and dispatch."""

    task_id: int
    wcet: float
    period: float
    abs_deadline: float

    def __post_init__(self) -> None:
        if not math.isfinite(self.wcet) or self.wcet <= 0.0:
            raise ValueError("wcet must be finite and strictly positive")
        if not math.isfinite(self.period) or self.period <= 0.0:
            raise ValueError("period must be finite and strictly positive")
        if not math.isfinite(self.abs_deadline) or self.abs_deadline < 0.0:
            raise ValueError("abs_deadline must be finite and non-negative")


def cpu_utilization(tasks: Sequence[EdfTask]) -> float:
    """Compute total CPU utilization U = sum(wcet_i / period_i)."""
    if not tasks:
        return 0.0
    ratios = [t.wcet / t.period for t in tasks]
    total = sum(ratios)
    if min(ratios) == max(ratios):
        total = min(ratios) * len(ratios)
    return total


def is_edf_schedulable(tasks: Sequence[EdfTask]) -> bool:
    """Return True when the periodic task set satisfies U <= 1.0."""
    return cpu_utilization(tasks) <= 1.0


def has_deadline_miss(tasks: Sequence[EdfTask], now: float) -> bool:
    """Return True if any ready task has missed its absolute deadline at now."""
    if not math.isfinite(now) or now < 0.0:
        raise ValueError("now must be finite and non-negative")
    return any(now > t.abs_deadline for t in tasks)


def select_next_task(tasks: Sequence[EdfTask]) -> EdfTask | None:
    """Select the task with the earliest absolute deadline (tie-break by lowest task_id)."""
    if not tasks:
        return None
    return min(tasks, key=lambda t: (t.abs_deadline, t.task_id))
