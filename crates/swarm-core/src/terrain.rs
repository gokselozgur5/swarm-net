//! Digital elevation model and line-of-sight helpers.

use crate::vec3::Vec3;

/// Elevation sample at a 2D coordinate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TerrainSample {
    pub x: f64,
    pub y: f64,
    pub elevation: f64,
}

/// Uniformly spaced 2D elevation grid.
#[derive(Debug, Clone, PartialEq)]
pub struct TerrainGrid {
    pub origin_x: f64,
    pub origin_y: f64,
    pub cell_size: f64,
    pub cols: usize,
    pub rows: usize,
    pub elevations: Vec<f64>,
}

impl TerrainGrid {
    /// Creates a new terrain grid, returning `None` on invalid dimensions.
    pub fn new(
        origin_x: f64,
        origin_y: f64,
        cell_size: f64,
        cols: usize,
        rows: usize,
        elevations: Vec<f64>,
    ) -> Option<Self> {
        if !origin_x.is_finite()
            || !origin_y.is_finite()
            || !cell_size.is_finite()
            || cell_size <= 0.0
            || cols == 0
            || rows == 0
        {
            return None;
        }
        let expected_len = cols.checked_mul(rows)?;
        if elevations.len() != expected_len {
            return None;
        }
        Some(Self {
            origin_x,
            origin_y,
            cell_size,
            cols,
            rows,
            elevations,
        })
    }

    /// Returns bilinearly interpolated elevation at `(x, y)`, clamped to grid bounds.
    pub fn elevation_at(&self, x: f64, y: f64) -> f64 {
        let gx = ((x - self.origin_x) / self.cell_size).clamp(0.0, (self.cols - 1) as f64);
        let gy = ((y - self.origin_y) / self.cell_size).clamp(0.0, (self.rows - 1) as f64);
        let x0 = gx.floor() as usize;
        let y0 = gy.floor() as usize;
        let x1 = (x0 + 1).min(self.cols - 1);
        let y1 = (y0 + 1).min(self.rows - 1);
        let tx = gx - x0 as f64;
        let ty = gy - y0 as f64;

        let e00 = self.elevations[y0 * self.cols + x0];
        let e10 = self.elevations[y0 * self.cols + x1];
        let e01 = self.elevations[y1 * self.cols + x0];
        let e11 = self.elevations[y1 * self.cols + x1];

        let ex0 = e00 + (e10 - e00) * tx;
        let ex1 = e01 + (e11 - e01) * tx;
        ex0 + (ex1 - ex0) * ty
    }

    /// Checks whether the straight segment between `a` and `b` clears the terrain.
    pub fn has_line_of_sight(&self, a: Vec3, b: Vec3, step_size: f64) -> bool {
        const MAX_LOS_STEPS: usize = 100_000;
        if !a.x.is_finite()
            || !a.y.is_finite()
            || !a.z.is_finite()
            || !b.x.is_finite()
            || !b.y.is_finite()
            || !b.z.is_finite()
            || !step_size.is_finite()
        {
            return false;
        }
        let step = if step_size > 0.0 {
            step_size
        } else {
            self.cell_size * 0.5
        };
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        let dz = b.z - a.z;
        let dist = (dx * dx + dy * dy + dz * dz).sqrt();
        if !dist.is_finite() {
            return false;
        }
        if dist <= f64::EPSILON {
            let elev = self.elevation_at(a.x, a.y);
            return elev.is_finite() && a.z >= elev;
        }
        let steps = (dist / step).ceil().clamp(1.0, MAX_LOS_STEPS as f64) as usize;
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let x = a.x + dx * t;
            let y = a.y + dy * t;
            let z = a.z + dz * t;
            let elev = self.elevation_at(x, y);
            if !elev.is_finite() || z < elev {
                return false;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_grid_dimensions() {
        assert!(TerrainGrid::new(0.0, 0.0, 0.0, 2, 2, vec![0.0; 4]).is_none());
        assert!(TerrainGrid::new(0.0, 0.0, 10.0, 2, 2, vec![0.0; 3]).is_none());
    }

    #[test]
    fn bilinear_elevation_interpolates_and_clamps() {
        let grid = TerrainGrid::new(0.0, 0.0, 10.0, 2, 2, vec![0.0, 10.0, 20.0, 30.0]).unwrap();
        assert!((grid.elevation_at(5.0, 5.0) - 15.0).abs() < 1e-9);
        assert!((grid.elevation_at(-5.0, -5.0) - 0.0).abs() < 1e-9);
        assert!((grid.elevation_at(25.0, 25.0) - 30.0).abs() < 1e-9);
    }

    #[test]
    fn line_of_sight_detects_ridge_occlusion() {
        let grid = TerrainGrid::new(0.0, 0.0, 10.0, 3, 1, vec![0.0, 50.0, 0.0]).unwrap();
        let a = Vec3::new(0.0, 0.0, 10.0);
        let b = Vec3::new(20.0, 0.0, 10.0);
        assert!(!grid.has_line_of_sight(a, b, 2.0));
        let high_a = Vec3::new(0.0, 0.0, 60.0);
        let high_b = Vec3::new(20.0, 0.0, 60.0);
        assert!(grid.has_line_of_sight(high_a, high_b, 2.0));
    }

    #[test]
    fn rejects_non_finite_parameters_and_dimension_overflow() {
        let ridge = vec![0.0, 500.0, 0.0];
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(TerrainGrid::new(0.0, 0.0, bad, 3, 1, ridge.clone()).is_none());
            assert!(TerrainGrid::new(bad, 0.0, 10.0, 3, 1, ridge.clone()).is_none());
            assert!(TerrainGrid::new(0.0, bad, 10.0, 3, 1, ridge.clone()).is_none());
        }
        let half_bits = 1usize << (usize::BITS / 2);
        assert!(TerrainGrid::new(0.0, 0.0, 10.0, half_bits, half_bits, vec![]).is_none());
    }

    #[test]
    fn line_of_sight_rejects_non_finite_and_bounds_tiny_step() {
        let grid = TerrainGrid::new(0.0, 0.0, 10.0, 3, 3, vec![500.0; 9]).unwrap();
        let a = Vec3::new(5.0, 5.0, 10.0);
        assert!(!grid.has_line_of_sight(a, Vec3::new(15.0, 5.0, 10.0), 0.0));
        assert!(!grid.has_line_of_sight(a, Vec3::new(f64::NAN, 5.0, 10.0), 0.0));
        assert!(!grid.has_line_of_sight(a, Vec3::new(15.0, 5.0, f64::NAN), 0.0));
        assert!(!grid.has_line_of_sight(
            Vec3::new(f64::NAN, 5.0, 10.0),
            Vec3::new(15.0, 5.0, 10.0),
            0.0,
        ));
        assert!(!grid.has_line_of_sight(
            Vec3::new(0.0, 0.0, 600.0),
            Vec3::new(20.0, 0.0, 600.0),
            f64::NAN,
        ));
        assert!(!grid.has_line_of_sight(
            Vec3::new(0.0, 0.0, 600.0),
            Vec3::new(20.0, 0.0, 600.0),
            f64::INFINITY,
        ));
        assert!(!grid.has_line_of_sight(
            Vec3::new(0.0, 0.0, 600.0),
            Vec3::new(f64::INFINITY, 0.0, 600.0),
            0.0,
        ));
        assert!(grid.has_line_of_sight(
            Vec3::new(0.0, 0.0, 600.0),
            Vec3::new(20.0, 0.0, 600.0),
            1e-12,
        ));
    }
}
