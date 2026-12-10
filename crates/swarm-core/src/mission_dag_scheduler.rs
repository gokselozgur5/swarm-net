//! Deterministic Kahn topological-sort mission DAG scheduler with cycle
//! detection and earliest-start-time critical-path makespan calculation.

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::fmt;

/// Errors returned when validating or scheduling a mission task DAG.
#[derive(Debug, Clone, PartialEq)]
pub enum MissionDagError {
    OutOfBoundsNode { node: usize, num_tasks: usize },
    NegativeDuration { node: usize, duration_s: f64 },
    NonFiniteDuration { node: usize },
    CycleDetected,
}

impl fmt::Display for MissionDagError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::OutOfBoundsNode { node, num_tasks } => {
                write!(f, "node {node} out of bounds for {num_tasks} tasks")
            }
            Self::NegativeDuration { node, duration_s } => {
                write!(f, "task {node} has negative duration {duration_s}")
            }
            Self::NonFiniteDuration { node } => {
                write!(f, "task {node} has non-finite duration")
            }
            Self::CycleDetected => write!(f, "cycle detected in mission DAG"),
        }
    }
}

impl std::error::Error for MissionDagError {}

/// Scheduled mission DAG result with topological order and critical-path metrics.
#[derive(Debug, Clone, PartialEq)]
pub struct MissionSchedule {
    pub topo_order: Vec<usize>,
    pub earliest_start_s: Vec<f64>,
    pub makespan_s: f64,
}

/// Validates task durations and dependency edges `(u, v)` meaning `u` precedes `v`.
pub fn validate_dag_inputs(
    durations_s: &[f64],
    edges: &[(usize, usize)],
) -> Result<(), MissionDagError> {
    for (node, &d) in durations_s.iter().enumerate() {
        if !d.is_finite() {
            return Err(MissionDagError::NonFiniteDuration { node });
        }
        if d < 0.0 {
            return Err(MissionDagError::NegativeDuration {
                node,
                duration_s: d,
            });
        }
    }
    let n = durations_s.len();
    for &(u, v) in edges {
        if u >= n {
            return Err(MissionDagError::OutOfBoundsNode {
                node: u,
                num_tasks: n,
            });
        }
        if v >= n {
            return Err(MissionDagError::OutOfBoundsNode {
                node: v,
                num_tasks: n,
            });
        }
    }
    Ok(())
}

/// Schedules a mission DAG using deterministic Kahn topological sort and
/// computes earliest-start times and critical-path makespan.
pub fn schedule_mission_dag(
    durations_s: &[f64],
    edges: &[(usize, usize)],
) -> Result<MissionSchedule, MissionDagError> {
    validate_dag_inputs(durations_s, edges)?;
    let n = durations_s.len();
    let mut adj = vec![Vec::new(); n];
    let mut indegree = vec![0usize; n];
    for &(u, v) in edges {
        adj[u].push(v);
        indegree[v] += 1;
    }

    let mut ready = BinaryHeap::new();
    for (node, &deg) in indegree.iter().enumerate() {
        if deg == 0 {
            ready.push(Reverse(node));
        }
    }

    let mut topo_order = Vec::with_capacity(n);
    let mut earliest_start_s = vec![0.0_f64; n];
    let mut makespan_s = 0.0_f64;

    while let Some(Reverse(u)) = ready.pop() {
        topo_order.push(u);
        let finish_u = earliest_start_s[u] + durations_s[u];
        if finish_u > makespan_s {
            makespan_s = finish_u;
        }
        for &v in &adj[u] {
            if finish_u > earliest_start_s[v] {
                earliest_start_s[v] = finish_u;
            }
            indegree[v] -= 1;
            if indegree[v] == 0 {
                ready.push(Reverse(v));
            }
        }
    }

    if topo_order.len() != n {
        return Err(MissionDagError::CycleDetected);
    }

    Ok(MissionSchedule {
        topo_order,
        earliest_start_s,
        makespan_s,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn schedules_diamond_dag_with_critical_path() {
        let durations = [2.0, 5.0, 1.5, 3.0];
        let edges = [(0, 1), (0, 2), (1, 3), (2, 3)];
        let sched = schedule_mission_dag(&durations, &edges).expect("valid DAG");
        assert_eq!(sched.topo_order, vec![0, 1, 2, 3]);
        assert_eq!(sched.earliest_start_s, vec![0.0, 2.0, 2.0, 7.0]);
        assert!((sched.makespan_s - 10.0).abs() < 1e-9);
    }

    #[test]
    fn handles_empty_dag() {
        let sched = schedule_mission_dag(&[], &[]).expect("empty DAG");
        assert!(sched.topo_order.is_empty());
        assert!(sched.earliest_start_s.is_empty());
        assert_eq!(sched.makespan_s, 0.0);
    }

    #[test]
    fn rejects_cycle_and_invalid_inputs() {
        assert_eq!(
            schedule_mission_dag(&[1.0, 1.0], &[(0, 1), (1, 0)]),
            Err(MissionDagError::CycleDetected)
        );
        assert_eq!(
            schedule_mission_dag(&[1.0], &[(0, 2)]),
            Err(MissionDagError::OutOfBoundsNode {
                node: 2,
                num_tasks: 1
            })
        );
        assert_eq!(
            schedule_mission_dag(&[-1.0], &[]),
            Err(MissionDagError::NegativeDuration {
                node: 0,
                duration_s: -1.0
            })
        );
        assert_eq!(
            schedule_mission_dag(&[f64::NAN], &[]),
            Err(MissionDagError::NonFiniteDuration { node: 0 })
        );
    }
}
