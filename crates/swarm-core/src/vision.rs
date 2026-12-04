//! Vision detection handoff and nearest-drone tasking.

use crate::vec3::Vec3;

/// A target detection produced by an onboard vision pipeline.
#[derive(Debug, Clone, PartialEq)]
pub struct Detection {
    pub id: u64,
    pub label: String,
    pub confidence: f64,
    pub position: Vec3,
}

/// A drone candidate eligible for vision handoff tasking.
#[derive(Debug, Clone, PartialEq)]
pub struct DroneCandidate {
    pub drone_id: u32,
    pub position: Vec3,
    pub available: bool,
}

/// Assignment pairing a vision detection with the selected drone.
#[derive(Debug, Clone, PartialEq)]
pub struct HandoffTask {
    pub detection_id: u64,
    pub drone_id: u32,
    pub distance: f64,
    pub target: Vec3,
}
