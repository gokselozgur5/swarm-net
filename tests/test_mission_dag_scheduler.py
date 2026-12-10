"""Unit tests for swarm_net.mission_dag_scheduler."""

import pytest

from swarm_net.mission_dag_scheduler import schedule_mission_dag


def test_schedules_diamond_dag_with_critical_path() -> None:
    sched = schedule_mission_dag([2.0, 5.0, 1.5, 3.0], [(0, 1), (0, 2), (1, 3), (2, 3)])
    assert sched.topo_order == [0, 1, 2, 3]
    assert sched.earliest_start_s == [0.0, 2.0, 2.0, 7.0]
    assert sched.makespan_s == pytest.approx(10.0)


def test_handles_empty_dag() -> None:
    sched = schedule_mission_dag([], [])
    assert sched.topo_order == []
    assert sched.earliest_start_s == []
    assert sched.makespan_s == 0.0


def test_rejects_cycle_and_invalid_inputs() -> None:
    with pytest.raises(ValueError, match="cycle"):
        schedule_mission_dag([1.0, 1.0], [(0, 1), (1, 0)])
    with pytest.raises(ValueError, match="out of bounds"):
        schedule_mission_dag([1.0], [(0, 2)])
    with pytest.raises(ValueError, match="negative"):
        schedule_mission_dag([-1.0], [])
    with pytest.raises(ValueError, match="non-finite"):
        schedule_mission_dag([float("nan")], [])
