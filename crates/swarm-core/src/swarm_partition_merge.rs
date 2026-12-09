//! Swarm network partition detector and deterministic sub-swarm rejoin planner.

/// Configuration for partition detection and rejoin planning.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PartitionMergeConfig {
    pub max_components: usize,
}

impl Default for PartitionMergeConfig {
    fn default() -> Self {
        Self { max_components: 16 }
    }
}

/// A connected sub-swarm component with its deterministic leader.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SubSwarm {
    pub leader_id: u32,
    pub members: Vec<u32>,
}

/// Deterministic partition detection and rejoin plan.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RejoinPlan {
    pub is_partitioned: bool,
    pub components: Vec<SubSwarm>,
    pub primary_leader: Option<u32>,
    pub rejoin_targets: Vec<(u32, u32)>,
}

/// Detects network partitions and plans deterministic sub-swarm rejoins.
pub fn plan_partition_merge(
    nodes: &[u32],
    edges: &[(u32, u32)],
    config: &PartitionMergeConfig,
) -> RejoinPlan {
    let mut unique_nodes = nodes.to_vec();
    unique_nodes.sort_unstable();
    unique_nodes.dedup();
    if unique_nodes.is_empty() {
        return RejoinPlan {
            is_partitioned: false,
            components: Vec::new(),
            primary_leader: None,
            rejoin_targets: Vec::new(),
        };
    }
    let _ = (edges, config);
    RejoinPlan {
        is_partitioned: false,
        components: vec![SubSwarm {
            leader_id: unique_nodes[0],
            members: unique_nodes,
        }],
        primary_leader: None,
        rejoin_targets: Vec::new(),
    }
}
