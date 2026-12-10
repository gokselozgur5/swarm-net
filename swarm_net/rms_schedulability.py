"""Rate-Monotonic Scheduling (RMS) exact RTA and Liu-Layland bound analyzer."""

from dataclasses import dataclass
import math
from typing import Iterable, List


@dataclass(frozen=True)
class RmsTask:
    period: float
    wcet: float


@dataclass(frozen=True)
class RmsResult:
    utilization: float
    liu_layland_bound: float
    liu_layland_pass: bool
    rta_schedulable: bool
    response_times: List[float]


def analyze_rms(tasks: Iterable[RmsTask]) -> RmsResult:
    """Compute Liu-Layland bound and exact fixed-point RTA schedulability."""
    task_list = list(tasks)
    if not task_list:
        raise ValueError("tasks must not be empty")
    for task in task_list:
        if not math.isfinite(task.period) or task.period <= 0.0:
            raise ValueError("task period must be finite and positive")
        if not math.isfinite(task.wcet) or task.wcet <= 0.0:
            raise ValueError("task wcet must be finite and positive")
    ordered = sorted(task_list, key=lambda t: t.period)
    n = len(ordered)
    utilization = sum(t.wcet / t.period for t in ordered)
    bound = n * (2.0 ** (1.0 / n) - 1.0)
    response_times: List[float] = []
    rta_schedulable = True
    for idx, task in enumerate(ordered):
        r = task.wcet
        while True:
            interference = sum(math.ceil(r / hp.period) * hp.wcet for hp in ordered[:idx])
            next_r = task.wcet + interference
            if next_r > task.period:
                rta_schedulable = False
                r = next_r
                break
            if abs(next_r - r) <= 1e-12:
                r = next_r
                break
            r = next_r
        response_times.append(r)
    return RmsResult(utilization, bound, utilization <= bound, rta_schedulable, response_times)
