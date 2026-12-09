/// Fitted 3D ground plane `nx*x + ny*y + nz*z + d = 0` with unit normal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GroundPlane {
    pub normal: [f64; 3],
    pub d: f64,
}

/// Configuration for deterministic 3D LiDAR ground-plane RANSAC.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RansacConfig {
    pub distance_threshold: f64,
    pub min_up_cos: f64,
}

/// Partition of input point indices into ground inliers and obstacles.
#[derive(Debug, Clone, PartialEq)]
pub struct RansacResult {
    pub plane: GroundPlane,
    pub inlier_indices: Vec<usize>,
    pub obstacle_indices: Vec<usize>,
}

/// Errors returned by deterministic ground-plane fitting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RansacError {
    InsufficientPoints,
    NonFinitePoint,
    InvalidConfig,
    NoValidPlane,
}

pub(crate) fn validate_inputs(
    points: &[[f64; 3]],
    cfg: RansacConfig,
) -> Result<(), RansacError> {
    if !cfg.distance_threshold.is_finite()
        || cfg.distance_threshold <= 0.0
        || !cfg.min_up_cos.is_finite()
        || !(0.0..=1.0).contains(&cfg.min_up_cos)
    {
        return Err(RansacError::InvalidConfig);
    }
    if points.len() < 3 {
        return Err(RansacError::InsufficientPoints);
    }
    if points.iter().any(|p| !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite()) {
        return Err(RansacError::NonFinitePoint);
    }
    Ok(())
}
