/// Configuration for the adaptive 1G-gated complementary attitude filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ComplementaryAttitudeConfig {
    pub alpha: f64,
    pub gravity: f64,
    pub accel_gate_g: f64,
}

impl Default for ComplementaryAttitudeConfig {
    fn default() -> Self {
        Self {
            alpha: 0.98,
            gravity: 9.80665,
            accel_gate_g: 0.25,
        }
    }
}

/// Roll and pitch angles in radians.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct AttitudeState {
    pub roll: f64,
    pub pitch: f64,
}

/// Validation and runtime errors for the complementary attitude filter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ComplementaryAttitudeError {
    InvalidAlpha,
    InvalidGravity,
    InvalidGate,
    NonPositiveDt,
    NonFiniteInput,
}

/// First-order gyro and accelerometer complementary roll/pitch filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ComplementaryAttitudeFilter {
    pub(crate) config: ComplementaryAttitudeConfig,
    pub(crate) state: AttitudeState,
    pub(crate) initialized: bool,
}

impl ComplementaryAttitudeFilter {
    /// Creates a new filter after validating configuration bounds.
    pub fn new(config: ComplementaryAttitudeConfig) -> Result<Self, ComplementaryAttitudeError> {
        if !config.alpha.is_finite() || !(0.0..=1.0).contains(&config.alpha) {
            return Err(ComplementaryAttitudeError::InvalidAlpha);
        }
        if !config.gravity.is_finite() || config.gravity <= 0.0 {
            return Err(ComplementaryAttitudeError::InvalidGravity);
        }
        if !config.accel_gate_g.is_finite() || config.accel_gate_g <= 0.0 {
            return Err(ComplementaryAttitudeError::InvalidGate);
        }
        Ok(Self {
            config,
            state: AttitudeState::default(),
            initialized: false,
        })
    }
}

impl ComplementaryAttitudeFilter {
    /// Returns the current roll and pitch estimate in radians.
    pub fn state(&self) -> AttitudeState {
        self.state
    }

    /// Resets the filter state and initialization flag.
    pub fn reset(&mut self) {
        self.state = AttitudeState::default();
        self.initialized = false;
    }

    /// Computes adaptive accelerometer trust in [0.0, 1.0] around 1G.
    pub fn accel_trust(&self, ax: f64, ay: f64, az: f64) -> f64 {
        let norm_g = (ax * ax + ay * ay + az * az).sqrt() / self.config.gravity;
        let dev_g = (norm_g - 1.0).abs();
        (1.0 - dev_g / self.config.accel_gate_g).clamp(0.0, 1.0)
    }

    /// Updates roll and pitch with gyro rates (rad/s) and accel (m/s^2).
    pub fn update(
        &mut self,
        gx: f64,
        gy: f64,
        ax: f64,
        ay: f64,
        az: f64,
        dt: f64,
    ) -> Result<AttitudeState, ComplementaryAttitudeError> {
        if !dt.is_finite() || dt <= 0.0 {
            return Err(ComplementaryAttitudeError::NonPositiveDt);
        }
        if ![gx, gy, ax, ay, az].iter().all(|v| v.is_finite()) {
            return Err(ComplementaryAttitudeError::NonFiniteInput);
        }
        let acc_roll = ay.atan2(az);
        let acc_pitch = (-ax).atan2((ay * ay + az * az).sqrt());
        if !self.initialized {
            self.state = AttitudeState {
                roll: acc_roll,
                pitch: acc_pitch,
            };
            self.initialized = true;
            return Ok(self.state);
        }
        let trust = self.accel_trust(ax, ay, az);
        let eff_alpha = 1.0 - (1.0 - self.config.alpha) * trust;
        let gyro_roll = self.state.roll + gx * dt;
        let gyro_pitch = self.state.pitch + gy * dt;
        self.state.roll = eff_alpha * gyro_roll + (1.0 - eff_alpha) * acc_roll;
        self.state.pitch = eff_alpha * gyro_pitch + (1.0 - eff_alpha) * acc_pitch;
        Ok(self.state)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_validation_rejects_invalid_bounds() {
        let bad_alpha = ComplementaryAttitudeConfig {
            alpha: 1.2,
            ..Default::default()
        };
        assert_eq!(
            ComplementaryAttitudeFilter::new(bad_alpha),
            Err(ComplementaryAttitudeError::InvalidAlpha)
        );
        let nan_alpha = ComplementaryAttitudeConfig {
            alpha: f64::NAN,
            ..Default::default()
        };
        assert_eq!(
            ComplementaryAttitudeFilter::new(nan_alpha),
            Err(ComplementaryAttitudeError::InvalidAlpha)
        );
        let bad_g = ComplementaryAttitudeConfig {
            gravity: 0.0,
            ..Default::default()
        };
        assert_eq!(
            ComplementaryAttitudeFilter::new(bad_g),
            Err(ComplementaryAttitudeError::InvalidGravity)
        );
        let bad_gate = ComplementaryAttitudeConfig {
            accel_gate_g: -0.1,
            ..Default::default()
        };
        assert_eq!(
            ComplementaryAttitudeFilter::new(bad_gate),
            Err(ComplementaryAttitudeError::InvalidGate)
        );
    }

    #[test]
    fn update_rejects_bad_dt_and_non_finite_inputs() {
        let mut f = ComplementaryAttitudeFilter::new(Default::default()).unwrap();
        assert_eq!(
            f.update(0.0, 0.0, 0.0, 0.0, 9.80665, 0.0),
            Err(ComplementaryAttitudeError::NonPositiveDt)
        );
        assert_eq!(
            f.update(f64::NAN, 0.0, 0.0, 0.0, 9.80665, 0.01),
            Err(ComplementaryAttitudeError::NonFiniteInput)
        );
    }

    #[test]
    fn gates_out_accel_when_deviating_from_1g_and_resets() {
        let mut f = ComplementaryAttitudeFilter::new(Default::default()).unwrap();
        let s0 = f.update(0.0, 0.0, 0.0, 0.0, 9.80665, 0.01).unwrap();
        assert!(s0.roll.abs() < 1e-9 && s0.pitch.abs() < 1e-9);
        assert!((f.accel_trust(0.0, 0.0, 9.80665) - 1.0).abs() < 1e-9);
        assert!(f.accel_trust(0.0, 0.0, 20.0).abs() < 1e-9);
        let s1 = f.update(1.0, 0.0, 0.0, 20.0, 20.0, 0.1).unwrap();
        assert!((s1.roll - 0.1).abs() < 1e-9);
        f.reset();
        assert_eq!(f.state(), AttitudeState::default());
    }
}
