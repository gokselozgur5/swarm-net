import math
import pytest
from swarm_net.swarm_task_rebalance import (
    RebalanceNode,
    RebalanceTask,
    TaskMigration,
    swarm_task_rebalance,
)


def test_guards_empty_zero_and_nan():
    with pytest.raises(ValueError):
        swarm_task_rebalance([], [], 0.2)
    with pytest.raises(ValueError):
        swarm_task_rebalance([RebalanceNode(0, 10.0, 0.0, False)], [], 0.2)
    with pytest.raises(ValueError):
        swarm_task_rebalance([RebalanceNode(0, 0.0, 0.0, True)], [], 0.2)
    with pytest.raises(ValueError):
        swarm_task_rebalance([RebalanceNode(0, math.nan, 0.0, True)], [], 0.2)


def test_reassigns_dropout_and_balances_load():
    nodes = [
        RebalanceNode(0, 10.0, 9.0, True),
        RebalanceNode(1, 10.0, 1.0, True),
        RebalanceNode(2, 10.0, 5.0, False),
    ]
    tasks = [
        RebalanceTask(100, 2, 2.0),
        RebalanceTask(101, 0, 3.0),
    ]
    migrations = swarm_task_rebalance(nodes, tasks, 0.2)
    assert migrations == [
        TaskMigration(100, 2, 1),
        TaskMigration(101, 0, 1),
    ]
