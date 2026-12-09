//! Gyro-compensated 2D optical flow odometry integrator.

use std::fmt;

/// Validation errors for optical flow odometry inputs and configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpticalFlowError {
    NonFiniteInput,
    InvalidAltitude,
    InvalidDt,
}

impl fmt::Display for OpticalFlowError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteInput => write!(f, "non-finite optical flow input"),
            Self::InvalidAltitude => write!(f, "AGL altitude must be positive"),
            Self::InvalidDt => write!(f, "dt must be positive"),
        }
    }
}

impl std::error::Error for OpticalFlowError {}

/// Single optical flow + gyro measurement sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OpticalFlowSample {
    pub flow_x_rad_s: f64,
    pub flow_y_rad_s: f64,
    pub gyro_x_rad_s: f64,
    pub gyro_y_rad_s: f64,
    pub agl_m: f64,
    pub dt_s: f64,
}

/// 2D ground-frame velocity and dead-reckoned position state.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct OpticalFlowState {
    pub vx_m_s: f64,
    pub vy_m_s: f64,
    pub pos_x_m: f64,
    pub pos_y_m: f64,
}

pub(crate) fn validate_sample(s: &OpticalFlowSample) -> Result<(), OpticalFlowError> {
    let vals = [
        s.flow_x_rad_s,
        s.flow_y_rad_s,
        s.gyro_x_rad_s,
        s.gyro_y_rad_s,
        s.agl_m,
        s.dt_s,
    ];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(OpticalFlowError::NonFiniteInput);
    }
    if s.agl_m <= 0.0 {
        return Err(OpticalFlowError::InvalidAltitude);
    }
    if s.dt_s <= 0.0 {
        return Err(OpticalFlowError::InvalidDt);
    }
    Ok(())
}

/// Integrates gyro-compensated optical flow into 2D velocity and position.
#[derive(Debug, Clone, Default)]
pub struct OpticalFlowOdometry {
    state: OpticalFlowState,
}

impl OpticalFlowOdometry {
    /// Creates a zero-initialized optical flow odometry integrator.
    pub fn new() -> Self {
        Self::default()
    }

    /// Returns the current velocity and dead-reckoned position state.
    pub fn state(&self) -> OpticalFlowState {
        self.state
    }

    /// Resets velocity and position back to zero.
    pub fn reset(&mut self) {
        self.state = OpticalFlowState::default();
    }

    /// Updates velocity and integrates position from one optical flow sample.
    pub fn update(
        &mut self,
        sample: OpticalFlowSample,
    ) -> Result<OpticalFlowState, OpticalFlowError> {
        validate_sample(&sample)?;
        let comp_x = sample.flow_x_rad_s - sample.gyro_x_rad_s;
        let comp_y = sample.flow_y_rad_s - sample.gyro_y_rad_s;
        self.state.vx_m_s = comp_x * sample.agl_m;
        self.state.vy_m_s = comp_y * sample.agl_m;
        self.state.pos_x_m += self.state.vx_m_s * sample.dt_s;
        self.state.pos_y_m += self.state.vy_m_s * sample.dt_s;
        Ok(self.state)
    }
}
