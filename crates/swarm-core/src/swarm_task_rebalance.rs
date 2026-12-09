/// Task migration and dropout reassignment optimizer for heterogeneous UAV swarms.
#[derive(Debug, Clone, PartialEq)]
pub struct RebalanceNode {
    pub id: usize,
    pub capacity: f64,
    pub load: f64,
    pub alive: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct RebalanceTask {
    pub id: usize,
    pub owner: usize,
    pub weight: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TaskMigration {
    pub task_id: usize,
    pub from_node: usize,
    pub to_node: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub enum RebalanceError {
    EmptyFleet,
    NoAliveNodes,
    InvalidValue,
    ZeroCapacity,
}

pub fn validate_rebalance_inputs(
    nodes: &[RebalanceNode],
    tasks: &[RebalanceTask],
) -> Result<(), RebalanceError> {
    if nodes.is_empty() {
        return Err(RebalanceError::EmptyFleet);
    }
    if !nodes.iter().any(|n| n.alive) {
        return Err(RebalanceError::NoAliveNodes);
    }
    for n in nodes {
        if !n.capacity.is_finite() || !n.load.is_finite() || n.capacity < 0.0 || n.load < 0.0 {
            return Err(RebalanceError::InvalidValue);
        }
        if n.alive && n.capacity == 0.0 {
            return Err(RebalanceError::ZeroCapacity);
        }
    }
    for t in tasks {
        if !t.weight.is_finite() || t.weight < 0.0 {
            return Err(RebalanceError::InvalidValue);
        }
    }
    Ok(())
}

pub fn swarm_task_rebalance(
    nodes: &[RebalanceNode],
    tasks: &[RebalanceTask],
    imbalance_threshold: f64,
) -> Result<Vec<TaskMigration>, RebalanceError> {
    validate_rebalance_inputs(nodes, tasks)?;
    if !imbalance_threshold.is_finite() || imbalance_threshold < 0.0 {
        return Err(RebalanceError::InvalidValue);
    }
    let mut alive_nodes: Vec<RebalanceNode> =
        nodes.iter().filter(|n| n.alive).cloned().collect();
    let mut migrations = Vec::new();
    let pick_least_loaded = |pool: &[RebalanceNode]| -> usize {
        pool.iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                (a.load / a.capacity)
                    .partial_cmp(&(b.load / b.capacity))
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|(idx, _)| idx)
            .unwrap_or(0)
    };
    for task in tasks {
        let owner_alive = alive_nodes.iter().any(|n| n.id == task.owner);
        if !owner_alive {
            let dst_idx = pick_least_loaded(&alive_nodes);
            alive_nodes[dst_idx].load += task.weight;
            migrations.push(TaskMigration {
                task_id: task.id,
                from_node: task.owner,
                to_node: alive_nodes[dst_idx].id,
            });
        }
    }
    if alive_nodes.len() > 1 {
        for task in tasks {
            let Some(src_idx) = alive_nodes.iter().position(|n| n.id == task.owner) else {
                continue;
            };
            let dst_idx = pick_least_loaded(&alive_nodes);
            let src_ratio = alive_nodes[src_idx].load / alive_nodes[src_idx].capacity;
            let dst_ratio = alive_nodes[dst_idx].load / alive_nodes[dst_idx].capacity;
            if src_idx != dst_idx && (src_ratio - dst_ratio) > imbalance_threshold {
                alive_nodes[src_idx].load = (alive_nodes[src_idx].load - task.weight).max(0.0);
                alive_nodes[dst_idx].load += task.weight;
                migrations.push(TaskMigration {
                    task_id: task.id,
                    from_node: alive_nodes[src_idx].id,
                    to_node: alive_nodes[dst_idx].id,
                });
            }
        }
    }
    Ok(migrations)
}
