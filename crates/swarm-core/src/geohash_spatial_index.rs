use std::collections::HashMap;

/// Error returned when spatial index inputs are invalid.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SpatialIndexError {
    InvalidCellSize,
    NonFiniteCoordinate,
    NegativeRadius,
}

/// 2D uniform spatial-grid hash index for fast radius neighbor queries.
#[derive(Debug, Clone)]
pub struct GeohashSpatialIndex {
    cell_size: f64,
    cells: HashMap<(i64, i64), Vec<(u64, f64, f64)>>,
}

impl GeohashSpatialIndex {
    /// Create a new spatial index with the given positive finite cell size.
    pub fn new(cell_size: f64) -> Result<Self, SpatialIndexError> {
        if !cell_size.is_finite() || cell_size <= 0.0 {
            return Err(SpatialIndexError::InvalidCellSize);
        }
        Ok(Self {
            cell_size,
            cells: HashMap::new(),
        })
    }

    pub fn cell_size(&self) -> f64 {
        self.cell_size
    }

    fn cell_coords(&self, x: f64, y: f64) -> Result<(i64, i64), SpatialIndexError> {
        if !x.is_finite() || !y.is_finite() {
            return Err(SpatialIndexError::NonFiniteCoordinate);
        }
        Ok((
            (x / self.cell_size).floor() as i64,
            (y / self.cell_size).floor() as i64,
        ))
    }
}
