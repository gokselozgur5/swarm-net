//! 2D Oriented Bounding Box (OBB) Separating Axis Theorem (SAT) collision
//! detection and Minimum Translation Vector (MTV) solver.

/// 2D Oriented Bounding Box defined by center, half-extents, and yaw angle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Obb2D {
    pub cx: f64,
    pub cy: f64,
    pub half_w: f64,
    pub half_h: f64,
    pub angle_rad: f64,
}

/// Result of a 2D OBB SAT collision query.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SatCollisionResult {
    pub colliding: bool,
    pub mtv_x: f64,
    pub mtv_y: f64,
    pub penetration_depth: f64,
}

/// Validation errors for 2D OBB inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ObbSatError {
    NonFiniteInput,
    NonPositiveHalfExtent,
}

/// Validates that an [`Obb2D`] has finite coordinates/angle and positive half-extents.
pub fn validate_obb(obb: &Obb2D) -> Result<(), ObbSatError> {
    if !obb.cx.is_finite()
        || !obb.cy.is_finite()
        || !obb.half_w.is_finite()
        || !obb.half_h.is_finite()
        || !obb.angle_rad.is_finite()
    {
        return Err(ObbSatError::NonFiniteInput);
    }
    if obb.half_w <= 0.0 || obb.half_h <= 0.0 {
        return Err(ObbSatError::NonPositiveHalfExtent);
    }
    Ok(())
}
