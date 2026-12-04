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
}
