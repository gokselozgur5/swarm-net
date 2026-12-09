//! 1D constant-velocity Kalman filter with Mahalanobis gating and Joseph-form update.

/// Error returned on invalid filter configuration or step inputs.
#[derive(Debug, Clone, PartialEq)]
pub enum Kalman1DError {
    NonFiniteInput(&'static str),
    NonPositiveValue(&'static str),
}

/// Configuration for [`ScalarKalmanFilter1D`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Kalman1DConfig {
    pub process_accel_var: f64,
    pub measurement_var: f64,
    pub mahalanobis_gate_sq: Option<f64>,
}

/// 1D constant-velocity Kalman filter tracking `[position, velocity]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScalarKalmanFilter1D {
    pub state: [f64; 2],
    pub cov: [[f64; 2]; 2],
    pub config: Kalman1DConfig,
}

pub(crate) fn check_finite(val: f64, name: &'static str) -> Result<f64, Kalman1DError> {
    if val.is_finite() { Ok(val) } else { Err(Kalman1DError::NonFiniteInput(name)) }
}

pub(crate) fn check_positive(val: f64, name: &'static str) -> Result<f64, Kalman1DError> {
    check_finite(val, name)?;
    if val > 0.0 { Ok(val) } else { Err(Kalman1DError::NonPositiveValue(name)) }
}

impl ScalarKalmanFilter1D {
    /// Creates a new filter after validating variances, gate, and initial state.
    pub fn new(init_pos: f64, init_vel: f64, init_pos_var: f64, init_vel_var: f64, config: Kalman1DConfig) -> Result<Self, Kalman1DError> {
        check_finite(init_pos, "init_pos")?;
        check_finite(init_vel, "init_vel")?;
        let p00 = check_positive(init_pos_var, "init_pos_var")?;
        let p11 = check_positive(init_vel_var, "init_vel_var")?;
        check_positive(config.process_accel_var, "process_accel_var")?;
        check_positive(config.measurement_var, "measurement_var")?;
        if let Some(gate) = config.mahalanobis_gate_sq {
            check_positive(gate, "mahalanobis_gate_sq")?;
        }
        Ok(Self { state: [init_pos, init_vel], cov: [[p00, 0.0], [0.0, p11]], config })
    }
}
