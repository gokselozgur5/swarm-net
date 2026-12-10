//! 3-axis accelerometer static gravity-vector roll/pitch estimator
//! with dynamic-acceleration linear-motion gating and confidence weight.

/// Configuration for accelerometer tilt estimation and dynamic-acceleration gating.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelTiltConfig {
    /// Expected nominal gravity magnitude in m/s^2 (must be finite and > 0).
    pub gravity_mps2: f64,
    /// Maximum allowed |norm - g| deviation for full-to-zero confidence ramp (m/s^2, >= 0).
    pub max_dyn_accel_mps2: f64,
}

impl Default for AccelTiltConfig {
    fn default() -> Self {
        Self {
            gravity_mps2: 9.80665,
            max_dyn_accel_mps2: 2.0,
        }
    }
}

/// Validation errors for accelerometer tilt estimation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccelTiltError {
    NonFiniteInput,
    ZeroNorm,
    InvalidGravity,
    InvalidGateThreshold,
}

/// Estimated roll/pitch angles and dynamic-acceleration gating metadata.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelTiltOutput {
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub accel_norm_mps2: f64,
    pub dyn_accel_dev_mps2: f64,
    pub confidence: f64,
    pub is_static: bool,
}

/// Validate accelerometer inputs and config, returning the Euclidean norm on success.
pub fn validate_inputs(
    ax: f64,
    ay: f64,
    az: f64,
    cfg: &AccelTiltConfig,
) -> Result<f64, AccelTiltError> {
    if !ax.is_finite() || !ay.is_finite() || !az.is_finite() {
        return Err(AccelTiltError::NonFiniteInput);
    }
    if !cfg.gravity_mps2.is_finite() || cfg.gravity_mps2 <= 0.0 {
        return Err(AccelTiltError::InvalidGravity);
    }
    if !cfg.max_dyn_accel_mps2.is_finite() || cfg.max_dyn_accel_mps2 < 0.0 {
        return Err(AccelTiltError::InvalidGateThreshold);
    }
    let norm = (ax * ax + ay * ay + az * az).sqrt();
    if norm <= f64::EPSILON {
        return Err(AccelTiltError::ZeroNorm);
    }
    Ok(norm)
}
