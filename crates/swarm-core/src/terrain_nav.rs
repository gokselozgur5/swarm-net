//! Terrain-following navigation primitives using DEM elevation grids.

/// Errors returned by terrain-following navigation operations.
#[derive(Debug, Clone, PartialEq)]
pub enum TerrainNavError {
    InvalidGridDimensions,
    DataLengthMismatch,
    NonPositiveResolution,
    OutOfBounds,
    InvalidConfig,
}

/// Configuration for terrain-following altitude and climb guidance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TerrainNavConfig {
    pub target_agl_m: f64,
    pub min_agl_m: f64,
    pub max_climb_rate_mps: f64,
    pub gain: f64,
}

/// Regular 2D Digital Elevation Model (DEM) grid in local ENU coordinates.
#[derive(Debug, Clone, PartialEq)]
pub struct DemGrid {
    pub cols: usize,
    pub rows: usize,
    pub resolution_m: f64,
    pub elevations_m: Vec<f64>,
}

impl DemGrid {
    /// Creates a new DEM grid after validating dimensions and resolution.
    pub fn new(cols: usize, rows: usize, resolution_m: f64, elevations_m: Vec<f64>) -> Result<Self, TerrainNavError> {
        if cols < 2 || rows < 2 {
            return Err(TerrainNavError::InvalidGridDimensions);
        }
        if resolution_m <= 0.0 || !resolution_m.is_finite() {
            return Err(TerrainNavError::NonPositiveResolution);
        }
        if elevations_m.len() != cols * rows {
            return Err(TerrainNavError::DataLengthMismatch);
        }
        Ok(Self { cols, rows, resolution_m, elevations_m })
    }
}
