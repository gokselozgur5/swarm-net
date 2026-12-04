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
        if cell_size <= 0.0 || cols == 0 || rows == 0 || elevations.len() != cols * rows {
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
        let step = if step_size > 0.0 { step_size } else { self.cell_size * 0.5 };
        let dist = a.distance(b);
        if dist <= f64::EPSILON {
            return a.z >= self.elevation_at(a.x, a.y);
        }
        let steps = (dist / step).ceil().max(1.0) as usize;
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let p = a + (b - a) * t;
            if p.z < self.elevation_at(p.x, p.y) {
                return false;
            }
        }
        true
    }
}
