//! Visual-Inertial Odometry (VIO) state estimation.

use crate::vec3::Vec3;

/// Raw IMU measurement sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub accel_mps2: Vec3,
    pub gyro_rps: Vec3,
    pub dt_s: f64,
}

/// Visual feature observation in body-frame displacement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VisualFeature {
    pub delta_pos_m: Vec3,
    pub quality: f64,
    pub tracked_count: usize,
}

/// Configuration parameters for VIO fusion.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VioConfig {
    pub gravity_mps2: f64,
    pub visual_gain: f64,
    pub min_features: usize,
    pub max_dt_s: f64,
}

impl Default for VioConfig {
    fn default() -> Self {
        Self {
            gravity_mps2: 9.80665,
            visual_gain: 0.35,
            min_features: 8,
            max_dt_s: 0.2,
        }
    }
}

/// Current estimated VIO navigation state.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct VioState {
    pub position_m: Vec3,
    pub velocity_mps: Vec3,
    pub confidence: f64,
}
