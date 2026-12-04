//! 6-DOF constant-velocity Extended Kalman Filter for 3D position and velocity tracking.

use crate::vec3::Vec3;

/// Noise parameters for the 6-state EKF.
#[derive(Debug, Clone, Copy)]
pub struct EkfConfig {
    /// Process noise variance for position states.
    pub process_noise_pos: f64,
    /// Process noise variance for velocity states.
    pub process_noise_vel: f64,
    /// Measurement noise variance for 3D position observations.
    pub measurement_noise_pos: f64,
    /// Initial diagonal covariance for all states.
    pub initial_covariance: f64,
}

impl Default for EkfConfig {
    fn default() -> Self {
        Self {
            process_noise_pos: 0.01,
            process_noise_vel: 0.1,
            measurement_noise_pos: 0.5,
            initial_covariance: 1.0,
        }
    }
}

/// 6-state EKF: [px, py, pz, vx, vy, vz].
#[derive(Debug, Clone)]
pub struct Ekf6D {
    state: [f64; 6],
    cov: [[f64; 6]; 6],
    config: EkfConfig,
}

impl Ekf6D {
    /// Create a new 6-state EKF initialized at the given position and velocity.
    pub fn new(pos: Vec3, vel: Vec3, config: EkfConfig) -> Self {
        let mut cov = [[0.0; 6]; 6];
        for (i, row) in cov.iter_mut().enumerate() {
            row[i] = config.initial_covariance;
        }
        Self {
            state: [pos.x, pos.y, pos.z, vel.x, vel.y, vel.z],
            cov,
            config,
        }
    }
}
