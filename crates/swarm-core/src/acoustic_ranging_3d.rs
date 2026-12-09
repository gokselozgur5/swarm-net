//! 3D multilateration acoustic ranging position solver.

/// 3D anchor position and measured acoustic range.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnchorMeasurement3d {
    pub position: [f64; 3],
    pub range: f64,
}

/// Configuration for the 3D Gauss-Newton solver.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RangingConfig3d {
    pub max_iterations: usize,
    pub convergence_tol: f64,
    pub damping: f64,
}

impl Default for RangingConfig3d {
    fn default() -> Self {
        Self {
            max_iterations: 32,
            convergence_tol: 1e-6,
            damping: 1e-6,
        }
    }
}

/// Validates anchor measurements for finiteness, non-negative ranges, and count.
pub fn validate_measurements(anchors: &[AnchorMeasurement3d]) -> Result<(), &'static str> {
    if anchors.len() < 4 {
        return Err("at least 4 anchors are required for 3D ranging");
    }
    for anchor in anchors {
        if anchor.position.iter().any(|v| !v.is_finite()) {
            return Err("anchor position must be finite");
        }
        if !anchor.range.is_finite() || anchor.range < 0.0 {
            return Err("anchor range must be finite and non-negative");
        }
    }
    Ok(())
}
