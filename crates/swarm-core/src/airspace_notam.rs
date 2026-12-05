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
