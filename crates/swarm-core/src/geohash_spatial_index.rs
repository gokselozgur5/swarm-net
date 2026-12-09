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

    /// Insert a node position into the spatial grid.
    pub fn insert(&mut self, id: u64, x: f64, y: f64) -> Result<(), SpatialIndexError> {
        let key = self.cell_coords(x, y)?;
        self.cells.entry(key).or_default().push((id, x, y));
        Ok(())
    }

    /// Remove all indexed points.
    pub fn clear(&mut self) {
        self.cells.clear();
    }

    /// Return sorted node IDs within Euclidean distance `radius` of `(x, y)`.
    pub fn query_radius(&self, x: f64, y: f64, radius: f64) -> Result<Vec<u64>, SpatialIndexError> {
        if !radius.is_finite() || radius < 0.0 {
            return Err(SpatialIndexError::NegativeRadius);
        }
        let (cx, cy) = self.cell_coords(x, y)?;
        let span = (radius / self.cell_size).ceil() as i64;
        let r2 = radius * radius;
        let mut hits = Vec::new();
        for dx in -span..=span {
            for dy in -span..=span {
                if let Some(bucket) = self.cells.get(&(cx + dx, cy + dy)) {
                    for &(id, px, py) in bucket {
                        let d2 = (px - x) * (px - x) + (py - y) * (py - y);
                        if d2 <= r2 {
                            hits.push(id);
                        }
                    }
                }
            }
        }
        hits.sort_unstable();
        Ok(hits)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_inputs() {
        assert_eq!(
            GeohashSpatialIndex::new(0.0).unwrap_err(),
            SpatialIndexError::InvalidCellSize
        );
        assert_eq!(
            GeohashSpatialIndex::new(f64::NAN).unwrap_err(),
            SpatialIndexError::InvalidCellSize
        );
        let mut idx = GeohashSpatialIndex::new(10.0).unwrap();
        assert_eq!(
            idx.insert(1, f64::INFINITY, 0.0).unwrap_err(),
            SpatialIndexError::NonFiniteCoordinate
        );
        assert_eq!(
            idx.query_radius(0.0, 0.0, -1.0).unwrap_err(),
            SpatialIndexError::NegativeRadius
        );
    }

    #[test]
    fn finds_neighbors_across_cell_boundaries() {
        let mut idx = GeohashSpatialIndex::new(10.0).unwrap();
        idx.insert(1, 9.5, 9.5).unwrap();
        idx.insert(2, 10.5, 10.5).unwrap();
        idx.insert(3, 30.0, 30.0).unwrap();
        let hits = idx.query_radius(10.0, 10.0, 2.0).unwrap();
        assert_eq!(hits, vec![1, 2]);
        idx.clear();
        assert!(idx.query_radius(10.0, 10.0, 50.0).unwrap().is_empty());
    }
}
