//! Polynomial temperature-dependent IMU bias and scale compensator.

/// Errors returned by IMU temperature compensation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuTempError {
    InvalidTemperature,
    TemperatureOutOfRange,
    InvalidSample,
    InvalidConfig,
}

/// Configuration for 2nd-order polynomial IMU temperature compensation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuTempConfig {
    pub ref_temp_c: f64,
    pub min_temp_c: f64,
    pub max_temp_c: f64,
    pub gyro_bias: [[f64; 3]; 3],
    pub gyro_scale: [[f64; 3]; 3],
    pub accel_bias: [[f64; 3]; 3],
    pub accel_scale: [[f64; 3]; 3],
}

/// Raw or compensated IMU measurement at a given temperature.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub temp_c: f64,
    pub gyro: [f64; 3],
    pub accel: [f64; 3],
}

impl ImuTempConfig {
    /// Validate temperature against finite and range bounds, returning delta T.
    pub fn validate_temp(&self, temp_c: f64) -> Result<f64, ImuTempError> {
        if !self.ref_temp_c.is_finite()
            || !self.min_temp_c.is_finite()
            || !self.max_temp_c.is_finite()
            || self.min_temp_c > self.max_temp_c
        {
            return Err(ImuTempError::InvalidConfig);
        }
        if !temp_c.is_finite() {
            return Err(ImuTempError::InvalidTemperature);
        }
        if temp_c < self.min_temp_c || temp_c > self.max_temp_c {
            return Err(ImuTempError::TemperatureOutOfRange);
        }
        Ok(temp_c - self.ref_temp_c)
    }
}
