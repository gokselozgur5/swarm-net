use crate::vec3::Vec3;

/// Supported 3D geofence volume shapes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GeofenceShape {
    /// Vertical cylinder centered at `(center.x, center.y)` with `radius` and altitude `[min_z, max_z]`.
    Cylinder {
        center: Vec3,
        radius: f64,
        min_z: f64,
        max_z: f64,
    },
    /// Axis-aligned bounding box defined by `min` and `max` corners.
    Aabb { min: Vec3, max: Vec3 },
}

/// 3D geofence boundary for containment and clamping queries.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Geofence {
    pub shape: GeofenceShape,
}

fn ordered_bounds(a: f64, b: f64) -> (f64, f64) {
    if a.is_nan() || b.is_nan() {
        (f64::NAN, f64::NAN)
    } else if a <= b {
        (a, b)
    } else {
        (b, a)
    }
}

fn safe_clamp(value: f64, a: f64, b: f64) -> f64 {
    let (lo, hi) = ordered_bounds(a, b);
    if lo.is_nan() {
        f64::NAN
    } else {
        value.clamp(lo, hi)
    }
}

impl Geofence {
    /// Create a new geofence from a shape definition.
    pub fn new(shape: GeofenceShape) -> Self {
        Self { shape }
    }

    /// Return true if `point` lies inside or on the boundary.
    pub fn contains(&self, point: Vec3) -> bool {
        match self.shape {
            GeofenceShape::Cylinder {
                center,
                radius,
                min_z,
                max_z,
            } => {
                let (lo_z, hi_z) = ordered_bounds(min_z, max_z);
                let dx = point.x - center.x;
                let dy = point.y - center.y;
                radius >= 0.0
                    && dx * dx + dy * dy <= radius * radius
                    && point.z >= lo_z
                    && point.z <= hi_z
            }
            GeofenceShape::Aabb { min, max } => {
                let (lo_x, hi_x) = ordered_bounds(min.x, max.x);
                let (lo_y, hi_y) = ordered_bounds(min.y, max.y);
                let (lo_z, hi_z) = ordered_bounds(min.z, max.z);
                point.x >= lo_x
                    && point.x <= hi_x
                    && point.y >= lo_y
                    && point.y <= hi_y
                    && point.z >= lo_z
                    && point.z <= hi_z
            }
        }
    }

    /// Clamp `point` to the nearest position inside or on the boundary.
    pub fn clamp_position(&self, point: Vec3) -> Vec3 {
        match self.shape {
            GeofenceShape::Cylinder {
                center,
                radius,
                min_z,
                max_z,
            } => {
                let r = radius.max(0.0);
                let dx = point.x - center.x;
                let dy = point.y - center.y;
                let dist_sq = dx * dx + dy * dy;
                let (cx, cy) = if dist_sq > r * r && dist_sq > 0.0 {
                    let scale = r / dist_sq.sqrt();
                    (center.x + dx * scale, center.y + dy * scale)
                } else {
                    (point.x, point.y)
                };
                Vec3::new(cx, cy, safe_clamp(point.z, min_z, max_z))
            }
            GeofenceShape::Aabb { min, max } => Vec3::new(
                safe_clamp(point.x, min.x, max.x),
                safe_clamp(point.y, min.y, max.y),
                safe_clamp(point.z, min.z, max.z),
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aabb_includes_each_face_and_excludes_points_beyond_it() {
        let fence = Geofence::new(GeofenceShape::Aabb {
            min: Vec3::new(-2.0, -3.0, 1.0),
            max: Vec3::new(4.0, 5.0, 6.0),
        });
        for (face, outside) in [
            ([-2., 0., 3.], [-3., 0., 3.]),
            ([4., 0., 3.], [5., 0., 3.]),
            ([0., -3., 3.], [0., -4., 3.]),
            ([0., 5., 3.], [0., 6., 3.]),
            ([0., 0., 1.], [0., 0., 0.]),
            ([0., 0., 6.], [0., 0., 7.]),
        ] {
            let [x, y, z] = face;
            assert!(fence.contains(Vec3::new(x, y, z)), "face {face:?}");
            let [x, y, z] = outside;
            assert!(!fence.contains(Vec3::new(x, y, z)), "outside {outside:?}");
        }
    }

    #[test]
    fn cylinder_includes_its_surfaces_and_excludes_points_below_its_floor() {
        let fence = Geofence::new(GeofenceShape::Cylinder {
            center: Vec3::new(0.0, 0.0, 0.0),
            radius: 3.0,
            min_z: 2.0,
            max_z: 8.0,
        });
        assert!(fence.contains(Vec3::new(0.0, 0.0, 2.0)));
        assert!(fence.contains(Vec3::new(0.0, 0.0, 8.0)));
        assert!(fence.contains(Vec3::new(3.0, 0.0, 5.0)));
        assert!(!fence.contains(Vec3::new(0.0, 0.0, 1.0)));
    }

    #[test]
    fn cylinder_contains_and_clamps() {
        let fence = Geofence::new(GeofenceShape::Cylinder {
            center: Vec3::new(0.0, 0.0, 0.0),
            radius: 10.0,
            min_z: 0.0,
            max_z: 50.0,
        });
        assert!(fence.contains(Vec3::new(3.0, 4.0, 25.0)));
        assert!(!fence.contains(Vec3::new(11.0, 0.0, 25.0)));
        assert!(!fence.contains(Vec3::new(0.0, 0.0, 60.0)));

        let clamped = fence.clamp_position(Vec3::new(20.0, 0.0, 60.0));
        assert!((clamped.x - 10.0).abs() < 1e-5);
        assert!(clamped.y.abs() < 1e-5);
        assert!((clamped.z - 50.0).abs() < 1e-5);
    }

    #[test]
    fn aabb_contains_and_clamps() {
        let fence = Geofence::new(GeofenceShape::Aabb {
            min: Vec3::new(-5.0, -5.0, 0.0),
            max: Vec3::new(5.0, 5.0, 10.0),
        });
        assert!(fence.contains(Vec3::new(0.0, 0.0, 5.0)));
        assert!(!fence.contains(Vec3::new(6.0, 0.0, 5.0)));

        let clamped = fence.clamp_position(Vec3::new(8.0, -10.0, 15.0));
        assert_eq!(clamped, Vec3::new(5.0, -5.0, 10.0));
    }

    #[test]
    fn clamp_and_contains_handle_inverted_nan_and_negative_bounds() {
        let swapped_aabb = Geofence::new(GeofenceShape::Aabb {
            min: Vec3::new(5.0, -5.0, 0.0),
            max: Vec3::new(-5.0, 5.0, 10.0),
        });
        assert!(swapped_aabb.contains(Vec3::new(0.0, 0.0, 5.0)));
        assert_eq!(
            swapped_aabb.clamp_position(Vec3::new(0.0, 0.0, 5.0)),
            Vec3::new(0.0, 0.0, 5.0)
        );

        let inverted_cyl = Geofence::new(GeofenceShape::Cylinder {
            center: Vec3::new(0.0, 0.0, 0.0),
            radius: 10.0,
            min_z: 50.0,
            max_z: 0.0,
        });
        assert!(inverted_cyl.contains(Vec3::new(0.0, 0.0, 25.0)));
        assert_eq!(
            inverted_cyl.clamp_position(Vec3::new(0.0, 0.0, 25.0)),
            Vec3::new(0.0, 0.0, 25.0)
        );

        let nan_aabb = Geofence::new(GeofenceShape::Aabb {
            min: Vec3::new(f64::NAN, -5.0, 0.0),
            max: Vec3::new(5.0, 5.0, 10.0),
        });
        let nan_clamped = nan_aabb.clamp_position(Vec3::new(0.0, 0.0, 5.0));
        assert!(nan_clamped.x.is_nan());
        assert_eq!((nan_clamped.y, nan_clamped.z), (0.0, 5.0));

        let neg_cyl = Geofence::new(GeofenceShape::Cylinder {
            center: Vec3::new(0.0, 0.0, 0.0),
            radius: -10.0,
            min_z: 0.0,
            max_z: 10.0,
        });
        assert!(!neg_cyl.contains(Vec3::new(5.0, 0.0, 5.0)));
        assert_eq!(
            neg_cyl.clamp_position(Vec3::new(20.0, 0.0, 5.0)),
            Vec3::new(0.0, 0.0, 5.0)
        );
    }
}
