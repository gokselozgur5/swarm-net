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

/// Greedily assigns UAVs to tasks in ascending cost order with optional max-cost gating.
pub fn greedy_match(
    cost_matrix: &[Vec<f64>],
    max_cost: Option<f64>,
) -> Result<MatchResult, MatcherError> {
    let n_tasks = validate_inputs(cost_matrix, max_cost)?;
    let n_uavs = cost_matrix.len();
    if n_uavs == 0 || n_tasks == 0 {
        return Ok(MatchResult {
            assignments: Vec::new(),
            total_cost: 0.0,
            unassigned_tasks: (0..n_tasks).collect(),
        });
    }

    let mut edges = Vec::with_capacity(n_uavs * n_tasks);
    for (u, row) in cost_matrix.iter().enumerate() {
        for (t, &cost) in row.iter().enumerate() {
            if max_cost.is_none_or(|limit| cost <= limit) {
                edges.push((cost, u, t));
            }
        }
    }
    edges.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));

    let mut uav_used = vec![false; n_uavs];
    let mut task_used = vec![false; n_tasks];
    let mut assignments = Vec::new();
    let mut total_cost = 0.0;

    for (cost, u, t) in edges {
        if !uav_used[u] && !task_used[t] {
            uav_used[u] = true;
            task_used[t] = true;
            total_cost += cost;
            assignments.push(TaskAssignment {
                uav_idx: u,
                task_idx: t,
                cost,
            });
        }
    }

    let unassigned_tasks = (0..n_tasks).filter(|&t| !task_used[t]).collect();
    Ok(MatchResult {
        assignments,
        total_cost,
        unassigned_tasks,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_basic_square_matching() {
        let costs = vec![vec![10.0, 2.0], vec![3.0, 8.0]];
        let res = greedy_match(&costs, None).unwrap();
        assert_eq!(res.assignments.len(), 2);
        assert_eq!(res.total_cost, 5.0);
        assert!(res.unassigned_tasks.is_empty());
    }

    #[test]
    fn test_max_cost_gating_leaves_unassigned() {
        let costs = vec![vec![1.0, 12.0], vec![15.0, 20.0]];
        let res = greedy_match(&costs, Some(5.0)).unwrap();
        assert_eq!(res.assignments.len(), 1);
        assert_eq!(
            res.assignments[0],
            TaskAssignment {
                uav_idx: 0,
                task_idx: 0,
                cost: 1.0
            }
        );
        assert_eq!(res.total_cost, 1.0);
        assert_eq!(res.unassigned_tasks, vec![1]);
    }

    #[test]
    fn test_rectangular_more_tasks_than_uavs() {
        let costs = vec![vec![4.0, 1.0, 3.0]];
        let res = greedy_match(&costs, None).unwrap();
        assert_eq!(res.assignments.len(), 1);
        assert_eq!(res.assignments[0].task_idx, 1);
        assert_eq!(res.unassigned_tasks, vec![0, 2]);
    }

    #[test]
    fn test_empty_matrix_and_zero_tasks() {
        let empty: Vec<Vec<f64>> = Vec::new();
        let res = greedy_match(&empty, None).unwrap();
        assert!(res.assignments.is_empty());
        assert_eq!(res.total_cost, 0.0);
        assert!(res.unassigned_tasks.is_empty());
    }

    #[test]
    fn test_validation_errors() {
        assert_eq!(
            greedy_match(&[vec![1.0], vec![1.0, 2.0]], None),
            Err(MatcherError::RaggedMatrix)
        );
        assert_eq!(
            greedy_match(&[vec![f64::NAN]], None),
            Err(MatcherError::NonFiniteCost)
        );
        assert_eq!(
            greedy_match(&[vec![f64::INFINITY]], None),
            Err(MatcherError::NonFiniteCost)
        );
        assert_eq!(
            greedy_match(&[vec![-1.0]], None),
            Err(MatcherError::NegativeCost)
        );
        assert_eq!(
            greedy_match(&[vec![1.0]], Some(0.0)),
            Err(MatcherError::NonPositiveMaxCost)
        );
    }
}
