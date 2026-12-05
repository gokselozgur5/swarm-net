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
