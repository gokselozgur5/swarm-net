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
}
