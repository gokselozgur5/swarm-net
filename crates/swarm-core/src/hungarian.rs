//! Optimal minimum-cost bipartite assignment using the Hungarian (Kuhn-Munkres) algorithm.

/// Result of solving a minimum-cost assignment problem.
#[derive(Debug, Clone, PartialEq)]
pub struct AssignmentResult {
    /// Pairings of `(worker_index, task_index)`.
    pub assignments: Vec<(usize, usize)>,
    /// Total cost of all selected pairings.
    pub total_cost: f64,
}

/// Errors returned when validating an assignment cost matrix.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HungarianError {
    /// Cost matrix rows have inconsistent lengths.
    RaggedMatrix,
    /// Cost matrix contains a NaN or infinite value.
    InvalidCost,
}
