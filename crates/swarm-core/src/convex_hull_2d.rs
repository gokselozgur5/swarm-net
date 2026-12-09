//! 2D Andrew monotone-chain convex hull, shoelace area, and perimeter calculator.

use std::fmt;

/// A 2D point in Cartesian coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point2D {
    pub x: f64,
    pub y: f64,
}

/// Result of a 2D convex hull computation.
#[derive(Debug, Clone, PartialEq)]
pub struct ConvexHullResult {
    /// Hull vertices in counter-clockwise order.
    pub vertices: Vec<Point2D>,
    /// Enclosed polygon area via the shoelace formula.
    pub area: f64,
    /// Total boundary perimeter of the convex hull.
    pub perimeter: f64,
}

/// Errors returned when computing a 2D convex hull.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ConvexHullError {
    EmptyInput,
    NonFiniteCoordinate,
}

impl fmt::Display for ConvexHullError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyInput => write!(f, "input point slice must not be empty"),
            Self::NonFiniteCoordinate => write!(f, "all point coordinates must be finite"),
        }
    }
}

impl std::error::Error for ConvexHullError {}

/// Validates that the input slice is non-empty and contains only finite coordinates.
pub fn validate_points(points: &[Point2D]) -> Result<(), ConvexHullError> {
    if points.is_empty() {
        return Err(ConvexHullError::EmptyInput);
    }
    if points.iter().any(|p| !p.x.is_finite() || !p.y.is_finite()) {
        return Err(ConvexHullError::NonFiniteCoordinate);
    }
    Ok(())
}
