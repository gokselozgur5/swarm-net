//! 3D Axis-Aligned Bounding Box (AABB) slab-method raycast intersection solver.

/// Errors returned when constructing or evaluating 3D AABB raycasts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RaycastError {
    /// Input coordinate or direction contains NaN or infinite values.
    NonFiniteInput,
    /// AABB min bound exceeds max bound on at least one axis.
    InvertedBounds,
    /// Ray direction vector has zero length.
    ZeroDirection,
}

/// 3D Axis-Aligned Bounding Box defined by minimum and maximum corners.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aabb3d {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

/// 3D ray defined by origin and direction vector.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ray3d {
    pub origin: [f64; 3],
    pub direction: [f64; 3],
}

/// Result of a successful 3D ray-AABB intersection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RaycastHit3d {
    pub t_near: f64,
    pub t_far: f64,
    pub hit_point: [f64; 3],
    pub normal: [f64; 3],
}

pub(crate) fn validate_vec3(v: [f64; 3]) -> Result<(), RaycastError> {
    if v.iter().all(|c| c.is_finite()) {
        Ok(())
    } else {
        Err(RaycastError::NonFiniteInput)
    }
}

impl Aabb3d {
    /// Constructs a validated 3D AABB.
    pub fn new(min: [f64; 3], max: [f64; 3]) -> Result<Self, RaycastError> {
        validate_vec3(min)?;
        validate_vec3(max)?;
        if min[0] > max[0] || min[1] > max[1] || min[2] > max[2] {
            return Err(RaycastError::InvertedBounds);
        }
        Ok(Self { min, max })
    }
}

impl Ray3d {
    /// Constructs a validated 3D ray.
    pub fn new(origin: [f64; 3], direction: [f64; 3]) -> Result<Self, RaycastError> {
        validate_vec3(origin)?;
        validate_vec3(direction)?;
        let len_sq = direction[0] * direction[0]
            + direction[1] * direction[1]
            + direction[2] * direction[2];
        if len_sq == 0.0 {
            return Err(RaycastError::ZeroDirection);
        }
        Ok(Self { origin, direction })
    }
}
