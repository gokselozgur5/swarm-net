"""Unit tests for swarm_net.mission_abort_fsm."""

import pytest

from swarm_net.mission_abort_fsm import (
    AbortConfig,
    AbortTrigger,
    MissionAbortFsm,
    MissionState,
)


def test_priority_override_prevents_downgrade() -> None:
    fsm = MissionAbortFsm()
    assert fsm.evaluate(AbortTrigger.COMMS_LOSS) == MissionState.HOLDING
    assert fsm.evaluate(AbortTrigger.CRITICAL_BATTERY) == MissionState.EMERGENCY_LANDING
    assert fsm.evaluate(AbortTrigger.COMMS_LOSS, dt_s=1.0) == MissionState.EMERGENCY_LANDING
    assert fsm.active_trigger == AbortTrigger.CRITICAL_BATTERY


def test_hold_timeout_escalates_to_rtl() -> None:
    fsm = MissionAbortFsm(AbortConfig(hold_timeout_s=5.0))
    assert fsm.evaluate(AbortTrigger.COMMS_LOSS) == MissionState.HOLDING
    assert fsm.evaluate(AbortTrigger.NONE, dt_s=3.0) == MissionState.HOLDING
    assert fsm.evaluate(AbortTrigger.NONE, dt_s=2.0) == MissionState.RETURNING_TO_LAUNCH


def test_resume_only_allowed_from_holding() -> None:
    fsm = MissionAbortFsm()
    with pytest.raises(RuntimeError):
        fsm.resume()
    fsm.evaluate(AbortTrigger.COMMS_LOSS)
    assert fsm.resume() == MissionState.ACTIVE
    assert fsm.active_trigger == AbortTrigger.NONE
    fsm.evaluate(AbortTrigger.OPERATOR_ABORT)
    with pytest.raises(RuntimeError):
        fsm.resume()


def test_non_finite_hold_timeout_raises_before_compare() -> None:
    finite = MissionAbortFsm()
    assert finite.evaluate(AbortTrigger.COMMS_LOSS, 0.0) == MissionState.HOLDING
    assert finite.evaluate(AbortTrigger.NONE, 16.0) == MissionState.RETURNING_TO_LAUNCH

    nan_fsm = MissionAbortFsm(AbortConfig(hold_timeout_s=float("nan")))
    assert nan_fsm.evaluate(AbortTrigger.COMMS_LOSS, 0.0) == MissionState.HOLDING
    with pytest.raises(ValueError):
        nan_fsm.evaluate(AbortTrigger.NONE, 16.0)
