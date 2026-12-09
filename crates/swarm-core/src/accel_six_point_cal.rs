//! 6-position static accelerometer bias and axis scale-factor calibrator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelSixPointConfig {
    pub gravity_mps2: f64,
    pub min_axis_span_mps2: f64,
    pub max_residual_mps2: f64,
}

impl Default for AccelSixPointConfig {
    fn default() -> Self {
        Self {
            gravity_mps2: 9.80665,
            min_axis_span_mps2: 5.0,
            max_residual_mps2: 0.25,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SixPointReadings {
    pub pos_x: [f64; 3],
    pub neg_x: [f64; 3],
    pub pos_y: [f64; 3],
    pub neg_y: [f64; 3],
    pub pos_z: [f64; 3],
    pub neg_z: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelCalParams {
    pub bias: [f64; 3],
    pub scale: [f64; 3],
    pub max_residual_mps2: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccelCalError {
    InvalidConfig,
    NonFiniteInput,
    DegenerateSpan,
    ResidualExceeded,
}

pub(crate) fn validate_config(cfg: &AccelSixPointConfig) -> Result<(), AccelCalError> {
    let ok = cfg.gravity_mps2.is_finite()
        && cfg.gravity_mps2 > 0.0
        && cfg.min_axis_span_mps2.is_finite()
        && cfg.min_axis_span_mps2 > 0.0
        && cfg.max_residual_mps2.is_finite()
        && cfg.max_residual_mps2 >= 0.0;
    if ok {
        Ok(())
    } else {
        Err(AccelCalError::InvalidConfig)
    }
}

pub(crate) fn validate_vec3(v: [f64; 3]) -> Result<(), AccelCalError> {
    if v.iter().all(|x| x.is_finite()) {
        Ok(())
    } else {
        Err(AccelCalError::NonFiniteInput)
    }
}
