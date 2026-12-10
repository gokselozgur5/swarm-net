use std::fmt;

/// Validation and matching errors for [`greedy_match`].
#[derive(Debug, Clone, PartialEq)]
pub enum MatcherError {
    RaggedMatrix,
    NonFiniteCost,
    NonPositiveMaxCost,
    NegativeCost,
}

impl fmt::Display for MatcherError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let msg = match self {
            Self::RaggedMatrix => "cost matrix rows must have equal length",
            Self::NonFiniteCost => "cost matrix contains NaN or infinite values",
            Self::NonPositiveMaxCost => "max_cost must be finite and strictly positive",
            Self::NegativeCost => "cost matrix contains negative values",
        };
        f.write_str(msg)
    }
}

impl std::error::Error for MatcherError {}

/// Single UAV-to-task assignment produced by the matcher.
#[derive(Debug, Clone, PartialEq)]
pub struct TaskAssignment {
    pub uav_idx: usize,
    pub task_idx: usize,
    pub cost: f64,
}

/// Complete matching output including total cost and unassigned tasks.
#[derive(Debug, Clone, PartialEq)]
pub struct MatchResult {
    pub assignments: Vec<TaskAssignment>,
    pub total_cost: f64,
    pub unassigned_tasks: Vec<usize>,
}

pub(crate) fn validate_inputs(
    cost_matrix: &[Vec<f64>],
    max_cost: Option<f64>,
) -> Result<usize, MatcherError> {
    if max_cost.is_some_and(|m| !m.is_finite() || m <= 0.0) {
        return Err(MatcherError::NonPositiveMaxCost);
    }
    let Some(first) = cost_matrix.first() else {
        return Ok(0);
    };
    let n_tasks = first.len();
    for row in cost_matrix {
        if row.len() != n_tasks {
            return Err(MatcherError::RaggedMatrix);
        }
        if row.iter().any(|c| !c.is_finite()) {
            return Err(MatcherError::NonFiniteCost);
        }
        if row.iter().any(|&c| c < 0.0) {
            return Err(MatcherError::NegativeCost);
        }
    }
    Ok(n_tasks)
}
