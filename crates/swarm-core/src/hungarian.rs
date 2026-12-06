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

/// Solves the minimum-cost bipartite assignment problem in O(n^3) time.
///
/// Supports square and rectangular matrices by padding to a square dimension.
pub fn solve_hungarian(costs: &[Vec<f64>]) -> Result<AssignmentResult, HungarianError> {
    if costs.is_empty() || costs[0].is_empty() {
        return Ok(AssignmentResult {
            assignments: Vec::new(),
            total_cost: 0.0,
        });
    }
    let rows = costs.len();
    let cols = costs[0].len();
    for row in costs {
        if row.len() != cols {
            return Err(HungarianError::RaggedMatrix);
        }
        if row.iter().any(|c| !c.is_finite()) {
            return Err(HungarianError::InvalidCost);
        }
    }
    let n = rows.max(cols);
    let mut u = vec![0.0_f64; n + 1];
    let mut v = vec![0.0_f64; n + 1];
    let mut p = vec![0_usize; n + 1];
    let mut way = vec![0_usize; n + 1];
    for i in 1..=rows {
        p[0] = i;
        let mut j0 = 0_usize;
        let mut minv = vec![f64::INFINITY; n + 1];
        let mut used = vec![false; n + 1];
        loop {
            used[j0] = true;
            let i0 = p[j0];
            let mut delta = f64::INFINITY;
            let mut j1 = 0_usize;
            for j in 1..=n {
                if !used[j] {
                    let c = if i0 <= rows && j <= cols {
                        costs[i0 - 1][j - 1]
                    } else {
                        0.0
                    };
                    let cur = c - u[i0] - v[j];
                    if cur < minv[j] {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if minv[j] < delta {
                        delta = minv[j];
                        j1 = j;
                    }
                }
            }
            for j in 0..=n {
                if used[j] {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
            if p[j0] == 0 {
                break;
            }
        }
        loop {
            let j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
            if j0 == 0 {
                break;
            }
        }
    }
    let mut assignments = Vec::with_capacity(rows.min(cols));
    let mut total_cost = 0.0_f64;
    for j in 1..=cols {
        if p[j] > 0 && p[j] <= rows {
            let w = p[j] - 1;
            let t = j - 1;
            assignments.push((w, t));
            total_cost += costs[w][t];
        }
    }
    assignments.sort_unstable_by_key(|&(w, _)| w);
    Ok(AssignmentResult {
        assignments,
        total_cost,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn square_matrix_optimal() {
        let costs = vec![
            vec![4.0, 1.0, 3.0],
            vec![2.0, 0.0, 5.0],
            vec![3.0, 2.0, 2.0],
        ];
        let res = solve_hungarian(&costs).unwrap();
        assert_eq!(res.assignments, vec![(0, 1), (1, 0), (2, 2)]);
        assert!((res.total_cost - 5.0).abs() < 1e-9);
    }

    #[test]
    fn rectangular_more_tasks_than_workers() {
        let costs = vec![vec![10.0, 2.0, 8.0], vec![1.0, 5.0, 3.0]];
        let res = solve_hungarian(&costs).unwrap();
        assert_eq!(res.assignments, vec![(0, 1), (1, 0)]);
        assert!((res.total_cost - 3.0).abs() < 1e-9);
    }

    #[test]
    fn rectangular_more_workers_than_tasks() {
        let costs = vec![vec![9.0, 2.0], vec![1.0, 8.0], vec![5.0, 6.0]];
        let res = solve_hungarian(&costs).unwrap();
        assert_eq!(res.assignments, vec![(0, 1), (1, 0)]);
        assert!((res.total_cost - 3.0).abs() < 1e-9);
    }

    #[test]
    fn empty_and_invalid_inputs() {
        assert_eq!(
            solve_hungarian(&[]).unwrap().assignments,
            Vec::<(usize, usize)>::new()
        );
        assert_eq!(
            solve_hungarian(&[vec![1.0], vec![1.0, 2.0]]),
            Err(HungarianError::RaggedMatrix)
        );
        assert_eq!(
            solve_hungarian(&[vec![f64::NAN]]),
            Err(HungarianError::InvalidCost)
        );
    }
}
