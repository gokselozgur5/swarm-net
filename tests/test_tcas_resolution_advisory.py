"""Unit tests for swarm_net.tcas_resolution_advisory."""

import math

from swarm_net.tcas_resolution_advisory import TcasAdvisory, TcasConfig, solve_tcas_advisory


def test_clear_on_nan_or_diverging() -> None:
    cfg = TcasConfig()
    assert solve_tcas_advisory(math.nan, -50.0, 1000.0, 0.0, 1000.0, 0.0, cfg) == TcasAdvisory.CLEAR
    assert solve_tcas_advisory(2000.0, 10.0, 1000.0, 0.0, 1000.0, 0.0, cfg) == TcasAdvisory.CLEAR


def test_ta_and_ra_climb_descend() -> None:
    cfg = TcasConfig()
    assert solve_tcas_advisory(3000.0, -100.0, 1000.0, 0.0, 1000.0, 0.0, cfg) == TcasAdvisory.TRAFFIC_ADVISORY
    assert solve_tcas_advisory(1000.0, -100.0, 1020.0, 0.0, 1000.0, 0.0, cfg) == TcasAdvisory.CLIMB
    assert solve_tcas_advisory(1000.0, -100.0, 980.0, 0.0, 1000.0, 0.0, cfg) == TcasAdvisory.DESCEND


def test_level_off_when_vertically_separated() -> None:
    cfg = TcasConfig()
    assert solve_tcas_advisory(500.0, -100.0, 1200.0, 0.0, 1000.0, 0.0, cfg) == TcasAdvisory.LEVEL_OFF
