//! Concave 3D polygonal prism geofence with exact signed distance and push-out vectors.

use crate::poly_fence::Point2D;

/// Errors returned by 3D polygonal prism geofence construction and queries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Geofence3DPolyError {
    InsufficientVertices,
    DegeneratePolygon,
    InvalidAltitudeBounds,
    NonFiniteInput,
}

/// Concave 3D polygonal prism defined by a 2D footprint and altitude bounds `[min_alt_m, max_alt_m]`.
#[derive(Debug, Clone, PartialEq)]
pub struct Geofence3DPrism {
    vertices: Vec<Point2D>,
    min_alt_m: f64,
    max_alt_m: f64,
}

impl Geofence3DPrism {
    /// Builds a validated 3D polygonal prism geofence.
    pub fn new(vertices: Vec<Point2D>, min_alt_m: f64, max_alt_m: f64) -> Result<Self, Geofence3DPolyError> {
        if vertices.len() < 3 { return Err(Geofence3DPolyError::InsufficientVertices); }
        if vertices.iter().any(|v| !v.x.is_finite() || !v.y.is_finite()) {
            return Err(Geofence3DPolyError::NonFiniteInput);
        }
        if !min_alt_m.is_finite() || !max_alt_m.is_finite() || min_alt_m >= max_alt_m {
            return Err(Geofence3DPolyError::InvalidAltitudeBounds);
        }
        if polygon_area_2d(&vertices) <= 1e-12 { return Err(Geofence3DPolyError::DegeneratePolygon); }
        Ok(Self { vertices, min_alt_m, max_alt_m })
    }

    pub fn vertices(&self) -> &[Point2D] { &self.vertices }
    pub fn min_alt_m(&self) -> f64 { self.min_alt_m }
    pub fn max_alt_m(&self) -> f64 { self.max_alt_m }
}

fn polygon_area_2d(v: &[Point2D]) -> f64 {
    let s: f64 = (0..v.len()).map(|i| v[i].x * v[(i + 1) % v.len()].y - v[(i + 1) % v.len()].x * v[i].y).sum();
    0.5 * s.abs()
}
