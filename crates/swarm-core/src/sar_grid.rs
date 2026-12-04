//! Search and Rescue (SAR) grid partitioning and lawnmower coverage planner.

/// Configuration for a rectangular SAR search area.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SarGridConfig {
    pub origin_x: f64,
    pub origin_y: f64,
    pub width_m: f64,
    pub height_m: f64,
    pub cell_size_m: f64,
    pub altitude_m: f64,
}

/// A discrete search sector in the SAR grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SarSector {
    pub id: usize,
    pub row: usize,
    pub col: usize,
    pub center_x: f64,
    pub center_y: f64,
    pub visited: bool,
}

/// Errors returned by [`SarGridPlanner`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SarGridError {
    InvalidDimensions,
    InvalidCellSize,
    InvalidAgentCount,
}

/// Deterministic SAR grid planner with sector partitioning and coverage tracking.
#[derive(Debug, Clone)]
pub struct SarGridPlanner {
    config: SarGridConfig,
    rows: usize,
    cols: usize,
    sectors: Vec<SarSector>,
}

impl SarGridPlanner {
    /// Builds a SAR grid from `config`, validating dimensions and cell size.
    pub fn new(config: SarGridConfig) -> Result<Self, SarGridError> {
        if config.width_m <= 0.0 || config.height_m <= 0.0 {
            return Err(SarGridError::InvalidDimensions);
        }
        if config.cell_size_m <= 0.0 {
            return Err(SarGridError::InvalidCellSize);
        }
        let cols = (config.width_m / config.cell_size_m).ceil() as usize;
        let rows = (config.height_m / config.cell_size_m).ceil() as usize;
        let mut sectors = Vec::with_capacity(rows * cols);
        for row in 0..rows {
            for col in 0..cols {
                let id = row * cols + col;
                let center_x = config.origin_x + (col as f64 + 0.5) * config.cell_size_m;
                let center_y = config.origin_y + (row as f64 + 0.5) * config.cell_size_m;
                sectors.push(SarSector { id, row, col, center_x, center_y, visited: false });
            }
        }
        Ok(Self { config, rows, cols, sectors })
    }

    /// Returns the grid dimensions as `(rows, cols)`.
    pub fn dimensions(&self) -> (usize, usize) {
        (self.rows, self.cols)
    }
}
