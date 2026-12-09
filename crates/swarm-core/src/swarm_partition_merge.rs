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

use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// Detects network partitions and plans deterministic sub-swarm rejoins.
pub fn plan_partition_merge(
    nodes: &[u32],
    edges: &[(u32, u32)],
    config: &PartitionMergeConfig,
) -> RejoinPlan {
    let node_set: BTreeSet<u32> = nodes.iter().copied().collect();
    if node_set.is_empty() {
        return RejoinPlan {
            is_partitioned: false,
            components: Vec::new(),
            primary_leader: None,
            rejoin_targets: Vec::new(),
        };
    }
    let mut adj: BTreeMap<u32, Vec<u32>> = node_set.iter().map(|&n| (n, Vec::new())).collect();
    for &(u, v) in edges {
        if u != v && node_set.contains(&u) && node_set.contains(&v) {
            adj.get_mut(&u).unwrap().push(v);
            adj.get_mut(&v).unwrap().push(u);
        }
    }
    let mut visited = BTreeSet::new();
    let mut components = Vec::new();
    for &start in &node_set {
        if !visited.insert(start) {
            continue;
        }
        let mut queue = VecDeque::from([start]);
        let mut members = Vec::new();
        while let Some(cur) = queue.pop_front() {
            members.push(cur);
            for &nxt in &adj[&cur] {
                if visited.insert(nxt) {
                    queue.push_back(nxt);
                }
            }
        }
        members.sort_unstable();
        components.push(SubSwarm {
            leader_id: members[0],
            members,
        });
    }
    components.sort_by(|a, b| {
        b.members
            .len()
            .cmp(&a.members.len())
            .then(a.leader_id.cmp(&b.leader_id))
    });
    components.truncate(config.max_components.max(1));
    let is_partitioned = components.len() > 1;
    let primary_leader = Some(components[0].leader_id);
    let rejoin_targets = components[1..]
        .iter()
        .map(|c| (c.leader_id, components[0].leader_id))
        .collect();
    RejoinPlan {
        is_partitioned,
        components,
        primary_leader,
        rejoin_targets,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_swarm_returns_no_partition() {
        let plan = plan_partition_merge(&[], &[], &PartitionMergeConfig::default());
        assert!(!plan.is_partitioned);
        assert!(plan.components.is_empty());
        assert_eq!(plan.primary_leader, None);
    }

    #[test]
    fn connected_swarm_is_not_partitioned() {
        let plan = plan_partition_merge(
            &[3, 1, 2],
            &[(1, 2), (2, 3), (1, 1)],
            &PartitionMergeConfig::default(),
        );
        assert!(!plan.is_partitioned);
        assert_eq!(plan.primary_leader, Some(1));
        assert!(plan.rejoin_targets.is_empty());
    }

    #[test]
    fn split_swarm_plans_deterministic_rejoin() {
        let plan = plan_partition_merge(
            &[10, 20, 30, 40, 50],
            &[(10, 20), (30, 40), (40, 50), (99, 10)],
            &PartitionMergeConfig::default(),
        );
        assert!(plan.is_partitioned);
        assert_eq!(plan.primary_leader, Some(30));
        assert_eq!(plan.rejoin_targets, vec![(10, 30)]);
    }
}
