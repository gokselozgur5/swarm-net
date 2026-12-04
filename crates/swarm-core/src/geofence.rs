use crate::vec3::Vec3;

/// Supported 3D geofence volume shapes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GeofenceShape {
    /// Vertical cylinder centered at `(center.x, center.y)` with `radius` and altitude `[min_z, max_z]`.
    Cylinder {
        center: Vec3,
        radius: f32,
        min_z: f32,
        max_z: f32,
    },
    /// Axis-aligned bounding box defined by `min` and `max` corners.
    Aabb { min: Vec3, max: Vec3 },
}

/// 3D geofence boundary for containment and clamping queries.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Geofence {
    pub shape: GeofenceShape,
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
                let dx = point.x - center.x;
                let dy = point.y - center.y;
                dx * dx + dy * dy <= radius * radius && point.z >= min_z && point.z <= max_z
            }
            GeofenceShape::Aabb { min, max } => {
                point.x >= min.x
                    && point.x <= max.x
                    && point.y >= min.y
                    && point.y <= max.y
                    && point.z >= min.z
                    && point.z <= max.z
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
                let dx = point.x - center.x;
                let dy = point.y - center.y;
                let dist_sq = dx * dx + dy * dy;
                let (cx, cy) = if dist_sq > radius * radius && dist_sq > 0.0 {
                    let scale = radius / dist_sq.sqrt();
                    (center.x + dx * scale, center.y + dy * scale)
                } else {
                    (point.x, point.y)
                };
                Vec3::new(cx, cy, point.z.clamp(min_z, max_z))
            }
            GeofenceShape::Aabb { min, max } => Vec3::new(
                point.x.clamp(min.x, max.x),
                point.y.clamp(min.y, max.y),
                point.z.clamp(min.z, max.z),
            ),
        }
    }
}
