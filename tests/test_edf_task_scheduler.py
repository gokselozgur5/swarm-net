"""Unit tests for swarm_net.edf_task_scheduler."""

import math
import pytest

from swarm_net.edf_task_scheduler import (
    EdfTask,
    cpu_utilization,
    has_deadline_miss,
    is_edf_schedulable,
    select_next_task,
)


def test_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        EdfTask(1, 0.0, 1.0, 1.0)
    with pytest.raises(ValueError):
        EdfTask(1, math.nan, 1.0, 1.0)
    with pytest.raises(ValueError):
        EdfTask(1, 0.2, 0.0, 1.0)
    with pytest.raises(ValueError):
        EdfTask(1, 0.2, math.inf, 1.0)
    with pytest.raises(ValueError):
        EdfTask(1, 0.2, 1.0, -0.1)


def test_utilization_and_schedulability() -> None:
    ok = [EdfTask(1, 1.0, 4.0, 4.0), EdfTask(2, 2.0, 5.0, 5.0)]
    assert cpu_utilization(ok) == pytest.approx(0.65)
    assert is_edf_schedulable(ok) is True

    overloaded = [EdfTask(1, 3.0, 4.0, 4.0), EdfTask(2, 2.0, 5.0, 5.0)]
    assert is_edf_schedulable(overloaded) is False


def test_deadline_miss_and_selection() -> None:
    tasks = [
        EdfTask(2, 0.5, 4.0, 3.0),
        EdfTask(1, 0.5, 4.0, 3.0),
        EdfTask(3, 0.5, 5.0, 5.0),
    ]
    assert has_deadline_miss(tasks, 3.0) is False
    assert has_deadline_miss(tasks, 3.1) is True
    assert select_next_task(tasks) == EdfTask(1, 0.5, 4.0, 3.0)
    assert select_next_task([]) is None


def test_cpu_utilization_reports_equal_task_ratio() -> None:
    ten = tuple(EdfTask(i, 0.1, 1.0, abs_deadline=1.0) for i in range(10))
    assert cpu_utilization(ten) == 1.0

    ten_heavy = tuple(EdfTask(i, 3.7, 1.0, abs_deadline=1.0) for i in range(10))
    assert cpu_utilization(ten_heavy) == 37.0

    one = (EdfTask(0, 0.1, 1.0, abs_deadline=1.0),)
    assert cpu_utilization(one) == 0.1

    mixed = (
        EdfTask(0, 0.1, 1.0, abs_deadline=1.0),
        EdfTask(1, 0.2, 1.0, abs_deadline=1.0),
    )
    assert cpu_utilization(mixed) == 0.30000000000000004

    assert cpu_utilization(()) == 0.0
