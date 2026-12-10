//! 2D 4-connected risk/elevation-weighted grid shortest-path Dijkstra solver.

/// Result of a successful weighted grid Dijkstra search.
#[derive(Debug, Clone, PartialEq)]
pub struct GridPathResult {
    pub path: Vec<(usize, usize)>,
    pub total_cost: f64,
}

/// Errors returned when validating inputs or searching a weighted grid.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WeightedGridError {
    EmptyGrid,
    RaggedGrid,
    OutOfBounds,
    InvalidCost,
    BlockedEndpoint,
    Unreachable,
}

pub(crate) fn validate_grid_inputs(
    grid: &[Vec<f64>],
    start: (usize, usize),
    goal: (usize, usize),
) -> Result<(usize, usize), WeightedGridError> {
    if grid.is_empty() || grid[0].is_empty() {
        return Err(WeightedGridError::EmptyGrid);
    }
    let cols = grid[0].len();
    for row in grid {
        if row.len() != cols {
            return Err(WeightedGridError::RaggedGrid);
        }
        for &cell in row {
            if cell.is_nan() || cell < 0.0 {
                return Err(WeightedGridError::InvalidCost);
            }
        }
    }
    let rows = grid.len();
    if start.0 >= rows || start.1 >= cols || goal.0 >= rows || goal.1 >= cols {
        return Err(WeightedGridError::OutOfBounds);
    }
    if !grid[start.0][start.1].is_finite() || !grid[goal.0][goal.1].is_finite() {
        return Err(WeightedGridError::BlockedEndpoint);
    }
    Ok((rows, cols))
}

use std::cmp::Ordering;
use std::collections::BinaryHeap;

#[derive(Copy, Clone, PartialEq)]
struct HeapNode {
    cost: f64,
    pos: (usize, usize),
}

impl Eq for HeapNode {}

impl Ord for HeapNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .cost
            .total_cmp(&self.cost)
            .then_with(|| self.pos.cmp(&other.pos))
    }
}

impl PartialOrd for HeapNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Finds the minimum-cost 4-connected path from `start` to `goal` on `grid`.
/// Cells with `f64::INFINITY` are treated as impassable obstacles.
pub fn weighted_grid_dijkstra(
    grid: &[Vec<f64>],
    start: (usize, usize),
    goal: (usize, usize),
) -> Result<GridPathResult, WeightedGridError> {
    let (rows, cols) = validate_grid_inputs(grid, start, goal)?;
    let mut dist = vec![vec![f64::INFINITY; cols]; rows];
    let mut prev = vec![vec![None; cols]; rows];
    let mut heap = BinaryHeap::new();
    dist[start.0][start.1] = 0.0;
    heap.push(HeapNode {
        cost: 0.0,
        pos: start,
    });

    while let Some(HeapNode { cost, pos: (r, c) }) = heap.pop() {
        if (r, c) == goal {
            let mut path = Vec::new();
            let mut cur = Some(goal);
            while let Some(p) = cur {
                path.push(p);
                cur = prev[p.0][p.1];
            }
            path.reverse();
            return Ok(GridPathResult {
                path,
                total_cost: cost,
            });
        }
        if cost > dist[r][c] {
            continue;
        }
        for (dr, dc) in [(-1isize, 0isize), (1, 0), (0, -1), (0, 1)] {
            let (nr, nc) = (r as isize + dr, c as isize + dc);
            if nr < 0 || nc < 0 || nr >= rows as isize || nc >= cols as isize {
                continue;
            }
            let (nr, nc) = (nr as usize, nc as usize);
            let step = grid[nr][nc];
            if !step.is_finite() {
                continue;
            }
            let next_cost = cost + step;
            if next_cost < dist[nr][nc] {
                dist[nr][nc] = next_cost;
                prev[nr][nc] = Some((r, c));
                heap.push(HeapNode {
                    cost: next_cost,
                    pos: (nr, nc),
                });
            }
        }
    }
    Err(WeightedGridError::Unreachable)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_lowest_risk_path_around_obstacles() {
        let grid = vec![
            vec![1.0, 9.0, 1.0],
            vec![1.0, f64::INFINITY, 1.0],
            vec![1.0, 1.0, 1.0],
        ];
        let res = weighted_grid_dijkstra(&grid, (0, 0), (0, 2)).unwrap();
        assert_eq!(
            res.path,
            vec![(0, 0), (1, 0), (2, 0), (2, 1), (2, 2), (1, 2), (0, 2)]
        );
        assert!((res.total_cost - 6.0).abs() < 1e-9);
    }

    #[test]
    fn start_equals_goal_returns_zero_cost() {
        let grid = vec![vec![5.0, 1.0], vec![1.0, 1.0]];
        let res = weighted_grid_dijkstra(&grid, (0, 0), (0, 0)).unwrap();
        assert_eq!(res.path, vec![(0, 0)]);
        assert_eq!(res.total_cost, 0.0);
    }

    #[test]
    fn unreachable_and_invalid_inputs_return_errors() {
        let blocked = vec![vec![1.0, f64::INFINITY], vec![f64::INFINITY, 1.0]];
        assert_eq!(
            weighted_grid_dijkstra(&blocked, (0, 0), (1, 1)),
            Err(WeightedGridError::Unreachable)
        );
        assert_eq!(
            weighted_grid_dijkstra(&[], (0, 0), (0, 0)),
            Err(WeightedGridError::EmptyGrid)
        );
        assert_eq!(
            weighted_grid_dijkstra(&[vec![1.0], vec![1.0, 2.0]], (0, 0), (0, 0)),
            Err(WeightedGridError::RaggedGrid)
        );
        assert_eq!(
            weighted_grid_dijkstra(&[vec![-1.0]], (0, 0), (0, 0)),
            Err(WeightedGridError::InvalidCost)
        );
        assert_eq!(
            weighted_grid_dijkstra(&[vec![f64::NAN]], (0, 0), (0, 0)),
            Err(WeightedGridError::InvalidCost)
        );
        assert_eq!(
            weighted_grid_dijkstra(&[vec![1.0]], (0, 0), (1, 0)),
            Err(WeightedGridError::OutOfBounds)
        );
        assert_eq!(
            weighted_grid_dijkstra(&[vec![f64::INFINITY]], (0, 0), (0, 0)),
            Err(WeightedGridError::BlockedEndpoint)
        );
    }
}
