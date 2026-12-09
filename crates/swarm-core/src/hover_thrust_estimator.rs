#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HoverThrustConfig {
    pub initial_hover_thrust: f64,
    pub min_hover_thrust: f64,
    pub max_hover_thrust: f64,
    pub process_noise: f64,
    pub measurement_noise: f64,
    pub gravity_mps2: f64,
}

impl Default for HoverThrustConfig {
    fn default() -> Self {
        Self {
            initial_hover_thrust: 0.5,
            min_hover_thrust: 0.1,
            max_hover_thrust: 0.9,
            process_noise: 1e-4,
            measurement_noise: 0.05,
            gravity_mps2: 9.80665,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HoverThrustError {
    InvalidConfig,
    NonFiniteInput,
    OutOfBoundsThrust,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HoverThrustEstimator {
    config: HoverThrustConfig,
    hover_thrust: f64,
    variance: f64,
}

impl HoverThrustEstimator {
    pub fn new(config: HoverThrustConfig) -> Result<Self, HoverThrustError> {
        let valid = config.initial_hover_thrust.is_finite()
            && config.min_hover_thrust.is_finite()
            && config.max_hover_thrust.is_finite()
            && config.process_noise.is_finite()
            && config.measurement_noise.is_finite()
            && config.gravity_mps2.is_finite()
            && config.min_hover_thrust > 0.0
            && config.max_hover_thrust <= 1.0
            && config.min_hover_thrust < config.max_hover_thrust
            && config.process_noise >= 0.0
            && config.measurement_noise > 0.0
            && config.gravity_mps2 > 0.0;
        if !valid {
            return Err(HoverThrustError::InvalidConfig);
        }
        let hover_thrust = config
            .initial_hover_thrust
            .clamp(config.min_hover_thrust, config.max_hover_thrust);
        Ok(Self {
            config,
            hover_thrust,
            variance: 0.05,
        })
    }

    pub fn hover_thrust(&self) -> f64 {
        self.hover_thrust
    }

    pub fn variance(&self) -> f64 {
        self.variance
    }

    pub fn update(&mut self, thrust_cmd: f64, accel_z_mps2: f64) -> Result<f64, HoverThrustError> {
        if !thrust_cmd.is_finite() || !accel_z_mps2.is_finite() {
            return Err(HoverThrustError::NonFiniteInput);
        }
        if thrust_cmd <= 0.0 || thrust_cmd > 1.0 {
            return Err(HoverThrustError::OutOfBoundsThrust);
        }

        let g = self.config.gravity_mps2;
        let h = self.hover_thrust;
        let predicted_accel = g * (thrust_cmd / h - 1.0);
        let innovation = accel_z_mps2 - predicted_accel;
        let jacobian = -g * thrust_cmd / (h * h);

        let p_pred = self.variance + self.config.process_noise;
        let s = jacobian * p_pred * jacobian + self.config.measurement_noise;
        let gain = p_pred * jacobian / s;

        self.hover_thrust = (h + gain * innovation)
            .clamp(self.config.min_hover_thrust, self.config.max_hover_thrust);
        self.variance = ((1.0 - gain * jacobian) * p_pred).max(1e-9);
        Ok(self.hover_thrust)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn converges_to_true_hover_thrust() {
        let mut est = HoverThrustEstimator::new(HoverThrustConfig::default()).unwrap();
        for _ in 0..80 {
            est.update(0.62, 0.0).unwrap();
        }
        assert!((est.hover_thrust() - 0.62).abs() < 0.01);
        assert!(est.variance() < 0.05);
    }

    #[test]
    fn clamps_within_configured_bounds() {
        let mut est = HoverThrustEstimator::new(HoverThrustConfig::default()).unwrap();
        for _ in 0..50 {
            est.update(0.99, -9.0).unwrap();
        }
        assert!((est.hover_thrust() - 0.9).abs() < 1e-6);

        for _ in 0..50 {
            est.update(0.05, 9.0).unwrap();
        }
        assert!((est.hover_thrust() - 0.1).abs() < 1e-6);
    }

    #[test]
    fn rejects_invalid_inputs_and_configs() {
        let bad_cfg = HoverThrustConfig {
            min_hover_thrust: 0.8,
            max_hover_thrust: 0.2,
            ..HoverThrustConfig::default()
        };
        assert_eq!(
            HoverThrustEstimator::new(bad_cfg),
            Err(HoverThrustError::InvalidConfig)
        );

        let mut est = HoverThrustEstimator::new(HoverThrustConfig::default()).unwrap();
        assert_eq!(
            est.update(f64::NAN, 0.0),
            Err(HoverThrustError::NonFiniteInput)
        );
        assert_eq!(
            est.update(0.5, f64::INFINITY),
            Err(HoverThrustError::NonFiniteInput)
        );
        assert_eq!(
            est.update(0.0, 0.0),
            Err(HoverThrustError::OutOfBoundsThrust)
        );
        assert_eq!(
            est.update(1.1, 0.0),
            Err(HoverThrustError::OutOfBoundsThrust)
        );
    }
}
