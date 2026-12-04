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

impl ImuPreintegrator {
    /// Integrate a single IMU sample into the pre-integrated delta state.
    pub fn integrate(&mut self, sample: ImuSample) -> Result<(), ImuPreintError> {
        if !sample.dt.is_finite()
            || sample.accel.iter().chain(sample.gyro.iter()).any(|v| !v.is_finite())
        {
            return Err(ImuPreintError::NonFiniteInput);
        }
        if sample.dt <= 0.0 {
            return Err(ImuPreintError::NonPositiveDt);
        }
        let dt = sample.dt;
        for i in 0..3 {
            let a = sample.accel[i] - self.bias.accel[i];
            let g = sample.gyro[i] - self.bias.gyro[i];
            self.delta_pos[i] += self.delta_vel[i] * dt + 0.5 * a * dt * dt;
            self.delta_vel[i] += a * dt;
            self.delta_rot[i] += g * dt;
        }
        self.dt_total += dt;
        self.sample_count += 1;
        Ok(())
    }
}
