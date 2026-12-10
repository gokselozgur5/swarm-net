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
