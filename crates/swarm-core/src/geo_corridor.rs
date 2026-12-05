//! 3D airspace corridor and time-slot reservation primitives.

use crate::vec3::Vec3;

/// Errors returned by 3D corridor reservation and conflict resolution.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum GeoCorridorError {
    InvalidCorridor(&'static str),
    InvalidTimeSlot,
    InvalidShiftConfig,
    DuplicateReservation(String),
    ReservationNotFound(String),
    NoFeasibleShift,
}

/// Half-open reservation time interval `[start_s, end_s)` in seconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimeSlot {
    pub start_s: f64,
    pub end_s: f64,
}

impl TimeSlot {
    pub fn new(start_s: f64, end_s: f64) -> Result<Self, GeoCorridorError> {
        if !start_s.is_finite() || !end_s.is_finite() || start_s >= end_s {
            return Err(GeoCorridorError::InvalidTimeSlot);
        }
        Ok(Self { start_s, end_s })
    }

    pub fn overlap_window(&self, other: &Self) -> Option<(f64, f64)> {
        let s = self.start_s.max(other.start_s);
        let e = self.end_s.min(other.end_s);
        if s < e { Some((s, e)) } else { None }
    }

    pub fn shifted(&self, delta_s: f64) -> Self {
        Self { start_s: self.start_s + delta_s, end_s: self.end_s + delta_s }
    }
}

/// 3D cylindrical airspace corridor bounded by an altitude envelope.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeoCorridor {
    pub start: Vec3,
    pub end: Vec3,
    pub radius_m: f64,
    pub min_alt_m: f64,
    pub max_alt_m: f64,
}

fn is_finite_vec3(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

impl GeoCorridor {
    pub fn validate(&self) -> Result<(), GeoCorridorError> {
        if !is_finite_vec3(self.start) || !is_finite_vec3(self.end) {
            return Err(GeoCorridorError::InvalidCorridor("endpoints must be finite"));
        }
        if !self.radius_m.is_finite() || self.radius_m <= 0.0 {
            return Err(GeoCorridorError::InvalidCorridor("radius_m must be positive"));
        }
        if !self.min_alt_m.is_finite() || !self.max_alt_m.is_finite() || self.min_alt_m >= self.max_alt_m {
            return Err(GeoCorridorError::InvalidCorridor("invalid altitude bounds"));
        }
        Ok(())
    }

    pub fn shifted_altitude(&self, delta_m: f64) -> Self {
        let mut next = *self;
        next.start.z += delta_m;
        next.end.z += delta_m;
        next.min_alt_m += delta_m;
        next.max_alt_m += delta_m;
        next
    }

    pub fn contains_point(&self, point: Vec3) -> Result<bool, GeoCorridorError> {
        self.validate()?;
        if !is_finite_vec3(point) || point.z < self.min_alt_m || point.z > self.max_alt_m {
            return Ok(false);
        }
        Ok(point_to_segment_distance_3d(point, self.start, self.end) <= self.radius_m)
    }
}

/// Computes the Euclidean distance from `point` to 3D segment `[start, end]`.
pub fn point_to_segment_distance_3d(point: Vec3, start: Vec3, end: Vec3) -> f64 {
    let seg = end.sub(start);
    let len_sq = seg.dot(seg);
    if len_sq <= 1e-12 {
        return point.sub(start).norm();
    }
    let t = (point.sub(start).dot(seg) / len_sq).clamp(0.0, 1.0);
    point.sub(start.add(seg.scale(t))).norm()
}
