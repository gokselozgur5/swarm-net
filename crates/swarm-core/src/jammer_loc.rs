//! RF jammer localization from distributed RSSI/SNR sensor observations.

use crate::vec3::Vec3;

/// Errors returned by jammer localization routines.
#[derive(Debug, Clone, PartialEq)]
pub enum JammerLocError {
    /// Fewer than three valid observations were provided.
    InsufficientObservations,
    /// Path-loss exponent or reference parameters are invalid.
    InvalidModelParams,
    /// Observations are geometrically degenerate or weights sum to zero.
    DegenerateGeometry,
}

/// A single sensor observation of a suspected jammer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorObservation {
    pub sensor_pos: Vec3,
    pub rssi_dbm: f64,
    pub snr_db: f64,
}

/// Estimated 3D position and uncertainty of the jammer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JammerEstimate {
    pub position: Vec3,
    pub uncertainty_m: f64,
    pub confidence: f64,
}
