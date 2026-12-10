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
