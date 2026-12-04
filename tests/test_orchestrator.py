"""Unit tests for multi-phase mission orchestrator."""

import pytest

from swarm_net.orchestrator import MissionOrchestrator, MissionPhase


def test_nominal_mission_progression() -> None:
    orch = MissionOrchestrator()
    assert orch.phase == MissionPhase.TAKEOFF
    expected = [
        MissionPhase.TRANSIT,
        MissionPhase.ORBIT,
        MissionPhase.RTH,
        MissionPhase.LAND,
        MissionPhase.COMPLETE,
    ]
    for phase in expected:
        assert orch.step(ready=True) == phase
    assert orch.history == [MissionPhase.TAKEOFF, *expected]


def test_step_holds_when_not_ready() -> None:
    orch = MissionOrchestrator()
    assert orch.step(ready=False) == MissionPhase.TAKEOFF
    assert orch.history == [MissionPhase.TAKEOFF]


def test_invalid_transition_raises() -> None:
    orch = MissionOrchestrator()
    with pytest.raises(ValueError, match="Invalid transition"):
        orch.transition(MissionPhase.LAND)


def test_abort_triggers_rth_and_records_reason() -> None:
    orch = MissionOrchestrator()
    orch.step(ready=True)
    assert orch.abort("low_battery") == MissionPhase.RTH
    assert orch.abort_reason == "low_battery"
    assert orch.step(ready=True) == MissionPhase.LAND


def test_abort_after_rth_keeps_phase() -> None:
    orch = MissionOrchestrator(initial_phase=MissionPhase.LAND)
    assert orch.abort("link_loss") == MissionPhase.LAND
    assert orch.abort_reason == "link_loss"
