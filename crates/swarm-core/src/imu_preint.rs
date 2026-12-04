//! IMU pre-integration between keyframes with bias correction.

/// Raw IMU measurement at a single timestamp.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub dt: f64,
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
}

/// Constant accelerometer and gyroscope bias estimates.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ImuBias {
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
}

/// Errors produced during IMU pre-integration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuPreintError {
    NonPositiveDt,
    NonFiniteInput,
}

/// Pre-integrated IMU delta state in body frame.
#[derive(Debug, Clone, PartialEq)]
pub struct ImuPreintegrator {
    pub bias: ImuBias,
    pub delta_pos: [f64; 3],
    pub delta_vel: [f64; 3],
    pub delta_rot: [f64; 3],
    pub dt_total: f64,
    pub sample_count: usize,
}

impl ImuPreintegrator {
    pub fn new(bias: ImuBias) -> Self {
        Self {
            bias,
            delta_pos: [0.0; 3],
            delta_vel: [0.0; 3],
            delta_rot: [0.0; 3],
            dt_total: 0.0,
            sample_count: 0,
        }
    }

    pub fn reset(&mut self, bias: ImuBias) {
        *self = Self::new(bias);
    }
}
