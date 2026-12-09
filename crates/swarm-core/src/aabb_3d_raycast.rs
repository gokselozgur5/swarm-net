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
        let len_sq =
            direction[0] * direction[0] + direction[1] * direction[1] + direction[2] * direction[2];
        if len_sq == 0.0 {
            return Err(RaycastError::ZeroDirection);
        }
        Ok(Self { origin, direction })
    }
}

/// Tests a 3D ray against an AABB using the slab method.
pub fn raycast_aabb_3d(ray: &Ray3d, aabb: &Aabb3d) -> Option<RaycastHit3d> {
    let mut t_min = f64::NEG_INFINITY;
    let mut t_max = f64::INFINITY;
    let mut hit_normal = [0.0; 3];

    for axis in 0..3 {
        let d = ray.direction[axis];
        let o = ray.origin[axis];
        if d.abs() < f64::EPSILON {
            if o < aabb.min[axis] || o > aabb.max[axis] {
                return None;
            }
            continue;
        }
        let inv_d = 1.0 / d;
        let mut t1 = (aabb.min[axis] - o) * inv_d;
        let mut t2 = (aabb.max[axis] - o) * inv_d;
        let mut n = [0.0; 3];
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
            n[axis] = 1.0;
        } else {
            n[axis] = -1.0;
        }
        if t1 > t_min {
            t_min = t1;
            hit_normal = n;
        }
        t_max = t_max.min(t2);
        if t_min > t_max {
            return None;
        }
    }

    if t_max < 0.0 {
        return None;
    }

    let t_near = t_min.max(0.0);
    let normal = if t_min < 0.0 { [0.0; 3] } else { hit_normal };
    let hit_point = [
        ray.origin[0] + ray.direction[0] * t_near,
        ray.origin[1] + ray.direction[1] * t_near,
        ray.origin[2] + ray.direction[2] * t_near,
    ];
    Some(RaycastHit3d {
        t_near,
        t_far: t_max,
        hit_point,
        normal,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_validation_guards() {
        assert_eq!(
            Aabb3d::new([1.0, 0.0, 0.0], [0.0, 1.0, 1.0]),
            Err(RaycastError::InvertedBounds)
        );
        assert_eq!(
            Aabb3d::new([f64::NAN, 0.0, 0.0], [1.0, 1.0, 1.0]),
            Err(RaycastError::NonFiniteInput)
        );
        assert_eq!(
            Ray3d::new([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
            Err(RaycastError::ZeroDirection)
        );
        assert_eq!(
            Ray3d::new([f64::INFINITY, 0.0, 0.0], [1.0, 0.0, 0.0]),
            Err(RaycastError::NonFiniteInput)
        );
    }

    #[test]
    fn test_raycast_hit_and_normal() {
        let aabb = Aabb3d::new([1.0, -1.0, -1.0], [3.0, 1.0, 1.0]).unwrap();
        let ray = Ray3d::new([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap();
        let hit = raycast_aabb_3d(&ray, &aabb).expect("expected hit");
        assert!((hit.t_near - 1.0).abs() < 1e-9);
        assert!((hit.t_far - 3.0).abs() < 1e-9);
        assert_eq!(hit.hit_point, [1.0, 0.0, 0.0]);
        assert_eq!(hit.normal, [-1.0, 0.0, 0.0]);
    }

    #[test]
    fn test_raycast_miss_and_inside() {
        let aabb = Aabb3d::new([-1.0, -1.0, -1.0], [1.0, 1.0, 1.0]).unwrap();
        let miss_ray = Ray3d::new([0.0, 2.0, 0.0], [1.0, 0.0, 0.0]).unwrap();
        assert!(raycast_aabb_3d(&miss_ray, &aabb).is_none());

        let behind_ray = Ray3d::new([2.0, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap();
        assert!(raycast_aabb_3d(&behind_ray, &aabb).is_none());

        let inside_ray = Ray3d::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let hit = raycast_aabb_3d(&inside_ray, &aabb).expect("expected hit from inside");
        assert!((hit.t_near - 0.0).abs() < 1e-9);
        assert!((hit.t_far - 1.0).abs() < 1e-9);
        assert_eq!(hit.normal, [0.0, 0.0, 0.0]);
    }
}
