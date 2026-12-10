"""Unit tests for swarm_net.swarm_comm_mst."""

import math
import pytest

from swarm_net.swarm_comm_mst import build_mst


def test_empty_and_single_node() -> None:
    empty = build_mst([], 100.0)
    assert empty.component_count == 0
    assert empty.edges == []

    single = build_mst([(1.0, 2.0, 3.0)], 100.0)
    assert single.component_count == 1
    assert single.edges == []
    assert single.total_weight_m == 0.0


def test_connected_3d_mst() -> None:
    pos = [(0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (10.0, 20.0, 0.0), (0.0, 5.0, 0.0)]
    topo = build_mst(pos, 50.0)
    assert topo.component_count == 1
    assert len(topo.edges) == 3
    assert math.isclose(topo.total_weight_m, 15.0 + math.sqrt(325.0), rel_tol=1e-9)


def test_range_gating_splits_components() -> None:
    pos = [(0.0, 0.0, 0.0), (5.0, 0.0, 0.0), (100.0, 0.0, 0.0), (106.0, 0.0, 0.0)]
    topo = build_mst(pos, 10.0)
    assert topo.component_count == 2
    assert len(topo.edges) == 2
    assert math.isclose(topo.total_weight_m, 11.0, rel_tol=1e-9)


def test_rejects_invalid_inputs() -> None:
    for bad_range in (0.0, -5.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            build_mst([], bad_range)
    with pytest.raises(ValueError):
        build_mst([(0.0, 0.0, 0.0), (math.nan, 1.0, 2.0)], 50.0)
