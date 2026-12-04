//! UWB (Ultra-Wideband) ranging and multilateration primitives.

use crate::vec3::Vec3;

/// Known UWB anchor position in 3D space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UwbAnchor {
    pub id: u32,
    pub position: Vec3,
}

/// Single UWB range measurement from an anchor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UwbMeasurement {
    pub anchor_id: u32,
    pub distance_m: f64,
    pub rssi_dbm: f64,
}

/// Errors returned by UWB localization solvers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UwbError {
    InsufficientAnchors,
    InvalidDistance,
    SingularGeometry,
    DidNotConverge,
}
