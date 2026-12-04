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
