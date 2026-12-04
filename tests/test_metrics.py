"""Unit tests for swarm_net.metrics KPIs."""

import math
import pytest

from swarm_net.metrics import (
    compute_collision_margin,
    compute_energy_kpis,
    compute_formation_error,
    compute_link_uptime,
    compute_swarm_kpis,
)
from swarm_net.models import DroneState, Vec3


def test_formation_error_empty_returns_zero() -> None:
    assert compute_formation_error({}, {}) == 0.0


def test_formation_error_matched_drones() -> None:
    positions = {
        "d1": Vec3(3.0, 4.0, 0.0),
        "d2": Vec3(0.0, 0.0, 0.0),
    }
    targets = {
        "d1": Vec3(0.0, 0.0, 0.0),
        "d2": Vec3(0.0, 0.0, 0.0),
        "d3": Vec3(10.0, 0.0, 0.0),
    }
    assert compute_formation_error(positions, targets) == pytest.approx(2.5)


def test_link_uptime_empty_and_mixed() -> None:
    assert compute_link_uptime([]) == 0.0
    assert compute_link_uptime([True, False, True, True]) == pytest.approx(0.75)
