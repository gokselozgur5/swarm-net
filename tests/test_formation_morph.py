"""Unit tests for dynamic formation morphing and role reassignment."""

import math
import pytest

from swarm_net.formation_morph import (
    FormationAgent,
    MorphConfig,
    assign_formation_roles,
    compute_corridor_slots,
    morph_formation,
    plan_transition_waypoints,
)
from swarm_net.models import Vec3


def test_corridor_slots_narrowing_and_validation() -> None:
    center = Vec3(0.0, 0.0, 20.0)
    wide = compute_corridor_slots("grid", center, 4, spacing=10.0, heading=0.0)
    narrow = compute_corridor_slots("grid", center, 4, spacing=10.0, heading=0.0, corridor_width=4.0)
    wide_span = max(p.y for p in wide) - min(p.y for p in wide)
    narrow_span = max(p.y for p in narrow) - min(p.y for p in narrow)
    assert wide_span == pytest.approx(10.0)
    assert narrow_span == pytest.approx(4.0)
    with pytest.raises(ValueError):
        compute_corridor_slots("grid", center, 4, corridor_width=0.0)


def test_assign_roles_join_and_drop_minimum_cost() -> None:
    agents = [
        FormationAgent("a1", Vec3(10.0, 0.0, 10.0), active=True),
        FormationAgent("a2", Vec3(0.0, 0.0, 10.0), active=True),
        FormationAgent("a3", Vec3(5.0, 5.0, 10.0), active=False),
    ]
    slots = [Vec3(1.0, 0.0, 10.0), Vec3(11.0, 0.0, 10.0)]
    assignments, cost, dropped = assign_formation_roles(agents, slots)
    assert assignments == {"a1": slots[1], "a2": slots[0]}
    assert cost == pytest.approx(2.0)
    assert dropped == ("a3",)
    with pytest.raises(ValueError):
        assign_formation_roles(agents, [slots[0]])
