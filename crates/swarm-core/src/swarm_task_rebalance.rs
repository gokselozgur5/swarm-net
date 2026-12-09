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
