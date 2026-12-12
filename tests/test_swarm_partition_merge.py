"""Unit tests for swarm_net.swarm_partition_merge."""

import pytest

from swarm_net.swarm_partition_merge import PartitionMergeConfig, plan_partition_merge


def test_empty_swarm_returns_no_partition() -> None:
    plan = plan_partition_merge([], [])
    assert not plan.is_partitioned
    assert plan.components == []
    assert plan.primary_leader is None


def test_connected_swarm_is_not_partitioned() -> None:
    plan = plan_partition_merge([3, 1, 2], [(1, 2), (2, 3), (1, 1)])
    assert not plan.is_partitioned
    assert plan.primary_leader == 1
    assert plan.rejoin_targets == []


def test_split_swarm_plans_deterministic_rejoin() -> None:
    plan = plan_partition_merge(
        [10, 20, 30, 40, 50],
        [(10, 20), (30, 40), (40, 50), (99, 10)],
        PartitionMergeConfig(max_components=8),
    )
    assert plan.is_partitioned
    assert plan.primary_leader == 30
    assert plan.rejoin_targets == [(10, 30)]


def test_nan_cap_rejected_and_two_nodes_stay_partitioned() -> None:
    with pytest.raises(ValueError, match="max_components must be finite"):
        plan_partition_merge([1, 2], [], PartitionMergeConfig(float("nan")))
    plan = plan_partition_merge([1, 2], [], PartitionMergeConfig(16))
    assert plan.is_partitioned
    assert len(plan.components) == 2
    assert plan.rejoin_targets == [(2, 1)]
