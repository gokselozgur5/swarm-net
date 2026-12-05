//! Dynamic NOTAM and TFR time-windowed 3D geofence primitives.

use crate::vec3::Vec3;

/// Errors returned by NOTAM validation and airspace queries.
#[derive(Debug, Clone, PartialEq)]
pub enum NotamError {
    EmptyId,
    InvalidTimeWindow,
    InvalidGeometry,
    InvalidMargin,
    NonFiniteInput,
    DuplicateNotice(String),
    NoticeNotFound(String),
}

/// Restriction severity associated with a dynamic NOTAM/TFR notice.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum NotamSeverity {
    Advisory,
    Restricted,
    Prohibited,
}

/// Active UTC epoch window `[start_epoch_s, end_epoch_s]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimeWindow {
    pub start_epoch_s: f64,
    pub end_epoch_s: f64,
}

impl TimeWindow {
    pub fn new(start_epoch_s: f64, end_epoch_s: f64) -> Result<Self, NotamError> {
        if !start_epoch_s.is_finite() || !end_epoch_s.is_finite() || start_epoch_s >= end_epoch_s {
            return Err(NotamError::InvalidTimeWindow);
        }
        Ok(Self { start_epoch_s, end_epoch_s })
    }

    pub fn is_active_at(&self, epoch_s: f64) -> bool {
        epoch_s.is_finite() && epoch_s >= self.start_epoch_s && epoch_s <= self.end_epoch_s
    }
}

/// 3D Temporary Flight Restriction volume shape.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TfrVolume {
    Cylinder { center: Vec3, radius_m: f64, min_alt_m: f64, max_alt_m: f64 },
    Box3d { min: Vec3, max: Vec3 },
}

/// Time-windowed NOTAM / TFR restriction entry.
#[derive(Debug, Clone, PartialEq)]
pub struct NotamNotice {
    pub id: String,
    pub severity: NotamSeverity,
    pub window: TimeWindow,
    pub volume: TfrVolume,
    pub reason: String,
}

/// Deterministic bypass advisory when a segment conflicts with an active TFR.
#[derive(Debug, Clone, PartialEq)]
pub struct RerouteAdvisory {
    pub notice_id: String,
    pub severity: NotamSeverity,
    pub entry_t: f64,
    pub waypoint: Vec3,
    pub climb_alt_m: Option<f64>,
}

fn vec3_finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}


impl TfrVolume {
    /// Validate finite coordinates and positive volume extent.
    pub fn validate(&self) -> Result<(), NotamError> {
        match *self {
            Self::Cylinder { center, radius_m, min_alt_m, max_alt_m } => {
                if !vec3_finite(center) || !radius_m.is_finite() || !min_alt_m.is_finite() || !max_alt_m.is_finite() {
                    return Err(NotamError::NonFiniteInput);
                }
                if radius_m <= 0.0 || min_alt_m >= max_alt_m {
                    return Err(NotamError::InvalidGeometry);
                }
                Ok(())
            }
            Self::Box3d { min, max } => {
                if !vec3_finite(min) || !vec3_finite(max) {
                    return Err(NotamError::NonFiniteInput);
                }
                if min.x >= max.x || min.y >= max.y || min.z >= max.z {
                    return Err(NotamError::InvalidGeometry);
                }
                Ok(())
            }
        }
    }

    /// Return true if `point` lies inside or on the volume inflated by `margin_m`.
    pub fn contains_point(&self, point: Vec3, margin_m: f64) -> bool {
        let m = margin_m.max(0.0);
        match *self {
            Self::Cylinder { center, radius_m, min_alt_m, max_alt_m } => {
                let dx = point.x - center.x;
                let dy = point.y - center.y;
                let r = radius_m + m;
                dx * dx + dy * dy <= r * r && point.z >= min_alt_m - m && point.z <= max_alt_m + m
            }
            Self::Box3d { min, max } => {
                point.x >= min.x - m && point.x <= max.x + m
                    && point.y >= min.y - m && point.y <= max.y + m
                    && point.z >= min.z - m && point.z <= max.z + m
            }
        }
    }
}
