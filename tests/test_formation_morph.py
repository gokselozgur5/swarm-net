"""Unit tests for dynamic formation morphing and role reassignment."""

import math
import pytest

from swarm_net.formation_morph import (
    FormationAgent,
    MorphConfig,
    _resolve_step_collisions,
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


def test_collision_free_crossing_and_smoothstep() -> None:
    starts = {"u1": Vec3(0.0, 0.0, 10.0), "u2": Vec3(10.0, 0.0, 10.0)}
    targets = {"u1": Vec3(10.0, 0.0, 10.0), "u2": Vec3(0.0, 0.0, 10.0)}
    wps_lin, min_dist = plan_transition_waypoints(starts, targets, steps=4, min_separation=3.0, smoothing="linear")
    assert min_dist >= 3.0 - 1e-6
    assert wps_lin["u1"][-1] == targets["u1"]
    wps_sm, _ = plan_transition_waypoints(starts, targets, steps=4, min_separation=0.0, smoothing="smoothstep")
    assert wps_sm["u1"][0].x < wps_lin["u1"][0].x
    assert wps_sm["u1"][-1] == targets["u1"]
    with pytest.raises(ValueError):
        plan_transition_waypoints(starts, targets, steps=0)


def test_morph_formation_end_to_end_and_empty() -> None:
    agents = [
        FormationAgent("d1", Vec3(-6.0, 4.0, 15.0)),
        FormationAgent("d2", Vec3(0.0, -4.0, 15.0)),
        FormationAgent("d3", Vec3(6.0, 4.0, 15.0)),
        FormationAgent("d4", Vec3(20.0, 20.0, 15.0), active=False),
    ]
    cfg = MorphConfig(min_separation=2.0, max_corridor_width=3.0, transition_steps=5, smoothing="smoothstep")
    plan = morph_formation(agents, "vee", Vec3(0.0, 0.0, 15.0), spacing=6.0, cfg=cfg)
    assert set(plan.assignments) == {"d1", "d2", "d3"}
    assert plan.dropped_ids == ("d4",)
    assert plan.min_inter_agent_dist >= 2.0 - 1e-6
    assert plan.max_displacement > 0.0
    empty = morph_formation([FormationAgent("d4", Vec3(0.0, 0.0, 0.0), active=False)], "line", Vec3(0.0, 0.0, 0.0))
    assert empty.assignments == {}
    assert math.isinf(empty.min_inter_agent_dist)


def test_duplicate_agent_ids_and_non_finite_positions_rejected() -> None:
    dup_active = [
        FormationAgent("a", Vec3(-20.0, 0.0, 10.0)),
        FormationAgent("a", Vec3(20.0, 0.0, 10.0)),
        FormationAgent("b", Vec3(0.0, 5.0, 10.0)),
    ]
    slots = [Vec3(-5.0, 0.0, 10.0), Vec3(0.0, 0.0, 10.0), Vec3(5.0, 0.0, 10.0)]
    with pytest.raises(ValueError, match="duplicate"):
        assign_formation_roles(dup_active, slots)
    with pytest.raises(ValueError, match="duplicate"):
        morph_formation(dup_active, "line", Vec3(0.0, 0.0, 10.0))

    dup_mixed = [
        FormationAgent("a", Vec3(0.0, 0.0, 10.0), active=True),
        FormationAgent("a", Vec3(5.0, 0.0, 10.0), active=False),
    ]
    with pytest.raises(ValueError, match="duplicate"):
        assign_formation_roles(dup_mixed, [Vec3(0.0, 0.0, 10.0)])
    with pytest.raises(ValueError, match="duplicate"):
        morph_formation(dup_mixed, "line", Vec3(0.0, 0.0, 10.0))

    non_finite = [FormationAgent("a", Vec3(math.nan, 0.0, 10.0))]
    with pytest.raises(ValueError, match="finite"):
        assign_formation_roles(non_finite, [Vec3(0.0, 0.0, 10.0)])
    with pytest.raises(ValueError, match="finite"):
        morph_formation(non_finite, "line", Vec3(0.0, 0.0, 10.0))


def test_non_finite_corridor_width_and_min_separation_rejected() -> None:
    for bad in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError, match="corridor_width"):
            compute_corridor_slots("line", Vec3(0.0, 0.0, 0.0), 3, corridor_width=bad)
        with pytest.raises(ValueError, match="min_separation"):
            plan_transition_waypoints(
                {"a": Vec3(0.0, 0.0, 0.0)},
                {"a": Vec3(1.0, 0.0, 0.0)},
                min_separation=bad,
            )


def _pair_at(d: float) -> tuple[dict[str, Vec3], float]:
    return _resolve_step_collisions({"a": Vec3(0.0, 0.0, 0.0), "b": Vec3(d, 0.0, 0.0)}, 1.0)


def test_corridor_span_at_or_below_1e_9_rejected() -> None:
    center = Vec3(0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="lateral span must exceed 1e-9"):
        compute_corridor_slots("vee", center, 3, spacing=5e-10, corridor_width=1e-12)
    slots = compute_corridor_slots(
        "vee", center, 3, spacing=5.0000005e-10, corridor_width=1e-12
    )
    assert (slots[0].x, slots[0].y, slots[0].z) == (0.0, 0.0, 0.0)
    assert (slots[1].x, slots[1].y, slots[1].z) == (
        -5.0000005e-10,
        5.0000000000005e-13,
        0.0,
    )
    assert (slots[2].x, slots[2].y, slots[2].z) == (
        -5.0000005e-10,
        -5.0000000000005e-13,
        0.0,
    )
    wide = compute_corridor_slots("vee", center, 3, spacing=5e-10, corridor_width=1.0)
    assert (wide[0].x, wide[0].y, wide[0].z) == (0.0, 0.0, 0.0)
    assert (wide[1].x, wide[1].y, wide[1].z) == (-5e-10, 5e-10, 0.0)
    assert (wide[2].x, wide[2].y, wide[2].z) == (-5e-10, -5e-10, 0.0)
    line = compute_corridor_slots("line", center, 2, spacing=1e-9, corridor_width=1e-12)
    assert (line[0].x, line[0].y, line[0].z) == (-5e-10, 0.0, 0.0)
    assert (line[1].x, line[1].y, line[1].z) == (5e-10, 0.0, 0.0)


def test_pair_gap_at_or_below_1e_9_rejected() -> None:
    pos, min_dist = _pair_at(0.0)
    assert (pos["a"].x, pos["a"].y, pos["a"].z) == (0.0, -0.500001, 0.0)
    assert (pos["b"].x, pos["b"].y, pos["b"].z) == (0.0, 0.500001, 0.0)
    assert min_dist == 1.000002
    with pytest.raises(ValueError, match="pair separation must exceed 1e-9"):
        _pair_at(1e-9)
    pos, min_dist = _pair_at(1.000001e-9)
    assert (pos["a"].x, pos["a"].y, pos["a"].z) == (-0.5000009994999995, 0.0, 0.0)
    assert (pos["b"].x, pos["b"].y, pos["b"].z) == (0.5000010005000005, 0.0, 0.0)
    assert min_dist == 1.000002
    pos, min_dist = _pair_at(1e-8)
    assert (pos["a"].x, pos["a"].y, pos["a"].z) == (-0.500000995, 0.0, 0.0)
    assert (pos["b"].x, pos["b"].y, pos["b"].z) == (0.500001005, 0.0, 0.0)
    assert min_dist == 1.0000019999999998
