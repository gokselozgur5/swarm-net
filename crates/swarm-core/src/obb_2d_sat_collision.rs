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

fn obb_axes(angle_rad: f64) -> [(f64, f64); 2] {
    let (s, c) = angle_rad.sin_cos();
    [(c, s), (-s, c)]
}

fn project_radius(obb: &Obb2D, axes: &[(f64, f64); 2], axis: (f64, f64)) -> f64 {
    let d0 = (axes[0].0 * axis.0 + axes[0].1 * axis.1).abs();
    let d1 = (axes[1].0 * axis.0 + axes[1].1 * axis.1).abs();
    obb.half_w * d0 + obb.half_h * d1
}

/// Tests two 2D OBBs for collision using 4-axis SAT and returns the MTV.
pub fn check_obb_2d_sat(a: &Obb2D, b: &Obb2D) -> Result<SatCollisionResult, ObbSatError> {
    validate_obb(a)?;
    validate_obb(b)?;
    let axes_a = obb_axes(a.angle_rad);
    let axes_b = obb_axes(b.angle_rad);
    let dx = b.cx - a.cx;
    let dy = b.cy - a.cy;
    let mut min_overlap = f64::INFINITY;
    let mut best_axis = (1.0, 0.0);

    for &axis in axes_a.iter().chain(axes_b.iter()) {
        let ra = project_radius(a, &axes_a, axis);
        let rb = project_radius(b, &axes_b, axis);
        let dist = (dx * axis.0 + dy * axis.1).abs();
        let overlap = (ra + rb) - dist;
        if overlap <= 0.0 {
            return Ok(SatCollisionResult {
                colliding: false,
                mtv_x: 0.0,
                mtv_y: 0.0,
                penetration_depth: 0.0,
            });
        }
        if overlap < min_overlap {
            min_overlap = overlap;
            let sign = if dx * axis.0 + dy * axis.1 < 0.0 { -1.0 } else { 1.0 };
            best_axis = (axis.0 * sign, axis.1 * sign);
        }
    }

    Ok(SatCollisionResult {
        colliding: true,
        mtv_x: best_axis.0 * min_overlap,
        mtv_y: best_axis.1 * min_overlap,
        penetration_depth: min_overlap,
    })
}
