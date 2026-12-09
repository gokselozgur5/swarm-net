"""Unit tests for deterministic mission DSL parser and validator."""

import pytest

from swarm_net.mission_dsl import DslValidationError, parse_mission_dsl


def test_parse_valid_mission_is_deterministic():
    dsl = """
    # Patrol mission
    FORMATION wedge
    SPEED 12.5
    WAYPOINT 10 20 30
    HOLD 5
    RTL
    """
    plan_a = parse_mission_dsl(dsl)
    plan_b = parse_mission_dsl(dsl)
    assert plan_a == plan_b
    assert plan_a.formation == "wedge"
    assert plan_a.speed_mps == 12.5
    assert plan_a.waypoints == [(10.0, 20.0, 30.0)]
    assert [d.command for d in plan_a.directives] == ["FORMATION", "SPEED", "WAYPOINT", "HOLD", "RTL"]


def test_rejects_unknown_command():
    with pytest.raises(DslValidationError, match="unknown command"):
        parse_mission_dsl("WARP 9")


def test_rejects_out_of_bounds_altitude_and_speed():
    with pytest.raises(DslValidationError, match="altitude"):
        parse_mission_dsl("WAYPOINT 0 0 600")
    with pytest.raises(DslValidationError, match="speed"):
        parse_mission_dsl("SPEED 100")


def test_rejects_empty_mission():
    with pytest.raises(DslValidationError, match="no directives"):
        parse_mission_dsl("# comment only\n   \n")


@pytest.mark.parametrize(
    "dsl",
    [
        "WAYPOINT nan 0 10",
        "WAYPOINT 0 inf 10",
        "WAYPOINT -inf 0 10",
        "HOLD nan",
        "HOLD inf",
        "HOLD -inf",
    ],
)
def test_rejects_non_finite_waypoint_and_hold_values(dsl):
    with pytest.raises(DslValidationError, match="Line 1:"):
        parse_mission_dsl(dsl)


@pytest.mark.parametrize(
    "dsl",
    [
        "WAYPOINT abc 0 10",
        "SPEED fast",
        "HOLD soon",
    ],
)
def test_rejects_non_numeric_tokens_as_dsl_validation_error(dsl):
    with pytest.raises(DslValidationError, match="Line 1:"):
        parse_mission_dsl(dsl)


def test_rejects_extra_rtl_arguments():
    with pytest.raises(DslValidationError, match="Line 2:"):
        parse_mission_dsl("HOLD 1\nRTL now please")


def test_grammar_split_is_documented_and_rust_commands_are_rejected():
    from pathlib import Path

    doc_path = Path(__file__).resolve().parents[1] / "docs" / "MISSION_DSL.md"
    assert doc_path.is_file(), "docs/MISSION_DSL.md must document the Python/Rust DSL split"
    text = doc_path.read_text(encoding="utf-8")
    for token in ("swarm_net/mission_dsl.py", "crates/swarm-core/src/mission_dsl.rs", "TAKEOFF", "FORMATION"):
        assert token in text

    with pytest.raises(DslValidationError, match="Line 1: unknown command 'TAKEOFF'"):
        parse_mission_dsl("TAKEOFF 10\nWAYPOINT 10 20 30 5\nLAND")
