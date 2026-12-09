//! 2D polygon geofence containment and keep-in/keep-out evaluation.

/// A 2D planar vertex in local ENU coordinates (meters).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point2D {
    pub x: f64,
    pub y: f64,
}

/// Enforcement mode for a polygon geofence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FenceMode {
    KeepIn,
    KeepOut,
}

/// 2D polygon geofence with optional altitude bounds.
#[derive(Debug, Clone, PartialEq)]
pub struct PolygonFence {
    pub vertices: Vec<Point2D>,
    pub mode: FenceMode,
    pub min_alt: f64,
    pub max_alt: f64,
}

impl PolygonFence {
    /// Returns true if `(x, y)` lies inside or on the boundary of the polygon.
    pub fn contains_2d(&self, x: f64, y: f64) -> bool {
        let n = self.vertices.len();
        if n < 3 {
            return false;
        }
        let mut inside = false;
        let mut j = n - 1;
        for i in 0..n {
            let vi = self.vertices[i];
            let vj = self.vertices[j];
            if point_on_segment(x, y, vi, vj) {
                return true;
            }
            let intersects = ((vi.y > y) != (vj.y > y))
                && (x < (vj.x - vi.x) * (y - vi.y) / (vj.y - vi.y) + vi.x);
            if intersects {
                inside = !inside;
            }
            j = i;
        }
        inside
    }

    /// Evaluates whether `(x, y, z)` is permitted under `FenceMode` and altitude bounds.
    pub fn is_allowed(&self, x: f64, y: f64, z: f64) -> bool {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return false;
        }
        if self.min_alt.is_nan() || self.max_alt.is_nan() || self.min_alt > self.max_alt {
            return false;
        }
        let in_alt = z >= self.min_alt && z <= self.max_alt;
        let in_poly = self.contains_2d(x, y);
        match self.mode {
            FenceMode::KeepIn => in_poly && in_alt,
            FenceMode::KeepOut => !(in_poly && in_alt),
        }
    }
}

fn point_on_segment(px: f64, py: f64, a: Point2D, b: Point2D) -> bool {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len_sq = dx * dx + dy * dy;
    let t = if len_sq > 1e-24 {
        ((px - a.x) * dx + (py - a.y) * dy) / len_sq
    } else {
        0.0
    }
    .clamp(0.0, 1.0);
    let qx = a.x + t * dx;
    let qy = a.y + t * dy;
    ((px - qx).powi(2) + (py - qy).powi(2)).sqrt() <= 1e-12
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square_fence(mode: FenceMode) -> PolygonFence {
        PolygonFence {
            vertices: vec![
                Point2D { x: 0.0, y: 0.0 },
                Point2D { x: 10.0, y: 0.0 },
                Point2D { x: 10.0, y: 10.0 },
                Point2D { x: 0.0, y: 10.0 },
            ],
            mode,
            min_alt: 5.0,
            max_alt: 50.0,
        }
    }

    #[test]
    fn unknown_position_or_altitude_band_never_grants_permission() {
        for mode in [FenceMode::KeepOut, FenceMode::KeepIn] {
            let mut fence = square_fence(mode);
            for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                assert!(!fence.is_allowed(bad, 5.0, 20.0));
                assert!(!fence.is_allowed(5.0, bad, 20.0));
                assert!(!fence.is_allowed(5.0, 5.0, bad));
            }
            for (min, max) in [(f64::NAN, 50.0), (5.0, f64::NAN), (50.0, 5.0)] {
                fence.min_alt = min;
                fence.max_alt = max;
                assert!(!fence.is_allowed(5.0, 5.0, 20.0));
            }
        }
    }

    #[test]
    fn keep_in_allows_inside_and_blocks_outside() {
        let fence = square_fence(FenceMode::KeepIn);
        assert!(fence.is_allowed(5.0, 5.0, 20.0));
        assert!(!fence.is_allowed(15.0, 5.0, 20.0));
        assert!(!fence.is_allowed(5.0, 5.0, 2.0));
        assert!(!fence.is_allowed(5.0, 5.0, 60.0));
    }

    #[test]
    fn keep_out_blocks_inside_and_allows_outside_or_above() {
        let fence = square_fence(FenceMode::KeepOut);
        assert!(!fence.is_allowed(5.0, 5.0, 20.0));
        assert!(fence.is_allowed(15.0, 5.0, 20.0));
        assert!(fence.is_allowed(5.0, 5.0, 60.0));
    }

    #[test]
    fn all_edges_and_vertices_count_as_inside() {
        let keep_in = square_fence(FenceMode::KeepIn);
        let keep_out = square_fence(FenceMode::KeepOut);
        let boundary = [
            (0.0, 5.0),
            (5.0, 0.0),
            (10.0, 5.0),
            (5.0, 10.0),
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 10.0),
            (0.0, 10.0),
        ];
        for (x, y) in boundary {
            assert!(keep_in.contains_2d(x, y), "contains_2d({x}, {y})");
            assert!(keep_in.is_allowed(x, y, 20.0), "keep_in({x}, {y})");
            assert!(!keep_out.is_allowed(x, y, 20.0), "keep_out({x}, {y})");
        }
    }
}
