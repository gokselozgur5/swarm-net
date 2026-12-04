//! Receding-horizon Model Predictive Control (MPC) for 3D point-mass kinematics.

use crate::vec3::Vec3;

/// Errors returned by MPC configuration or solver invocations.
#[derive(Debug, Clone, PartialEq)]
pub enum MpcError {
    InvalidHorizon,
    InvalidTimeStep,
    InvalidWeight,
    EmptyReference,
}

/// Tuning parameters and physical bounds for `MpcController`.
#[derive(Debug, Clone, PartialEq)]
pub struct MpcConfig {
    pub horizon: usize,
    pub dt: f64,
    pub pos_weight: f64,
    pub vel_weight: f64,
    pub accel_weight: f64,
    pub max_accel: f64,
    pub max_speed: f64,
    pub iterations: usize,
    pub step_size: f64,
}

impl Default for MpcConfig {
    fn default() -> Self {
        Self {
            horizon: 8,
            dt: 0.1,
            pos_weight: 4.0,
            vel_weight: 0.5,
            accel_weight: 0.1,
            max_accel: 10.0,
            max_speed: 15.0,
            iterations: 20,
            step_size: 0.15,
        }
    }
}

impl MpcConfig {
    /// Validates horizon, time step, and cost weights.
    pub fn validate(&self) -> Result<(), MpcError> {
        if self.horizon == 0 {
            return Err(MpcError::InvalidHorizon);
        }
        if !self.dt.is_finite() || self.dt <= 0.0 {
            return Err(MpcError::InvalidTimeStep);
        }
        let weights_ok = self.pos_weight >= 0.0
            && self.vel_weight >= 0.0
            && self.accel_weight > 0.0
            && self.max_accel > 0.0
            && self.max_speed > 0.0;
        if !weights_ok {
            return Err(MpcError::InvalidWeight);
        }
        Ok(())
    }
}
