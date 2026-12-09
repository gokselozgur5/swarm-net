//! 3D cubic Bezier trajectory evaluator with curvature and arc length.

/// Validation errors for 3D cubic Bezier trajectory evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BezierError {
    /// A control point coordinate is NaN or infinite.
    NonFiniteControlPoint,
    /// Parameter `t` is NaN, infinite, or outside `[0.0, 1.0]`.
    InvalidParameter,
    /// Arc-length subdivision count must be at least 2 and even.
    InvalidSteps,
}

/// Evaluated state along a 3D cubic Bezier curve at parameter `t`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BezierSample {
    pub position: [f64; 3],
    pub velocity: [f64; 3],
    pub curvature: f64,
}

/// 3D cubic Bezier curve defined by four control points.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CubicBezier3D {
    pub p0: [f64; 3],
    pub p1: [f64; 3],
    pub p2: [f64; 3],
    pub p3: [f64; 3],
}

impl CubicBezier3D {
    /// Creates a new 3D cubic Bezier curve after validating finite coordinates.
    pub fn new(
        p0: [f64; 3],
        p1: [f64; 3],
        p2: [f64; 3],
        p3: [f64; 3],
    ) -> Result<Self, BezierError> {
        for pt in [p0, p1, p2, p3] {
            if !pt.iter().all(|v| v.is_finite()) {
                return Err(BezierError::NonFiniteControlPoint);
            }
        }
        Ok(Self { p0, p1, p2, p3 })
    }

    fn validate_t(t: f64) -> Result<(), BezierError> {
        if !t.is_finite() || !(0.0..=1.0).contains(&t) {
            return Err(BezierError::InvalidParameter);
        }
        Ok(())
    }
}
