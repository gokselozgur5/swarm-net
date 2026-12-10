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

/// Estimate static roll/pitch from 3-axis accelerometer readings with dynamic-accel gating.
pub fn estimate_accel_tilt(
    ax: f64,
    ay: f64,
    az: f64,
    cfg: &AccelTiltConfig,
) -> Result<AccelTiltOutput, AccelTiltError> {
    let norm = validate_inputs(ax, ay, az, cfg)?;
    let roll_rad = ay.atan2(az);
    let pitch_rad = (-ax).atan2((ay * ay + az * az).sqrt());
    let dev = (norm - cfg.gravity_mps2).abs();
    let is_static = dev <= cfg.max_dyn_accel_mps2;
    let confidence = if cfg.max_dyn_accel_mps2 == 0.0 {
        if dev == 0.0 {
            1.0
        } else {
            0.0
        }
    } else {
        (1.0 - dev / cfg.max_dyn_accel_mps2).clamp(0.0, 1.0)
    };
    Ok(AccelTiltOutput {
        roll_rad,
        pitch_rad,
        accel_norm_mps2: norm,
        dyn_accel_dev_mps2: dev,
        confidence,
        is_static,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn level_stationary_returns_zero_angles_and_full_confidence() {
        let cfg = AccelTiltConfig::default();
        let out = estimate_accel_tilt(0.0, 0.0, cfg.gravity_mps2, &cfg).unwrap();
        assert!(out.roll_rad.abs() < 1e-12);
        assert!(out.pitch_rad.abs() < 1e-12);
        assert!(out.is_static);
        assert!((out.confidence - 1.0).abs() < 1e-12);
    }

    #[test]
    fn dynamic_accel_beyond_gate_zeroes_confidence() {
        let cfg = AccelTiltConfig::default();
        let out = estimate_accel_tilt(0.0, 0.0, cfg.gravity_mps2 + 3.0, &cfg).unwrap();
        assert!(!out.is_static);
        assert_eq!(out.confidence, 0.0);
    }

    #[test]
    fn rejects_invalid_inputs_and_config() {
        let cfg = AccelTiltConfig::default();
        assert_eq!(
            estimate_accel_tilt(f64::NAN, 0.0, 9.8, &cfg),
            Err(AccelTiltError::NonFiniteInput)
        );
        assert_eq!(
            estimate_accel_tilt(0.0, 0.0, 0.0, &cfg),
            Err(AccelTiltError::ZeroNorm)
        );
        let bad_g = AccelTiltConfig {
            gravity_mps2: -1.0,
            ..cfg
        };
        assert_eq!(
            estimate_accel_tilt(0.0, 0.0, 9.8, &bad_g),
            Err(AccelTiltError::InvalidGravity)
        );
    }
}
