//! 2D/3D wind vector estimator from ground velocity and airspeed/heading.

/// Configuration for the wind vector EKF estimator.
#[derive(Debug, Clone, Copy)]
pub struct WindConfig {
    pub process_noise: f64,
    pub measurement_noise: f64,
    pub alpha: f64,
    pub max_wind_speed: f64,
}

impl Default for WindConfig {
    fn default() -> Self {
        Self {
            process_noise: 0.05,
            measurement_noise: 0.5,
            alpha: 0.3,
            max_wind_speed: 60.0,
        }
    }
}

impl WindConfig {
    /// Returns true when all configuration parameters are finite and valid.
    pub fn is_valid(&self) -> bool {
        self.process_noise.is_finite()
            && self.process_noise >= 0.0
            && self.measurement_noise.is_finite()
            && self.measurement_noise > 0.0
            && self.alpha.is_finite()
            && (0.0..=1.0).contains(&self.alpha)
            && self.max_wind_speed.is_finite()
            && self.max_wind_speed > 0.0
    }
}

/// Single airspeed and ground-velocity measurement sample.
#[derive(Debug, Clone, Copy)]
pub struct WindSample {
    pub ground_vel: [f64; 3],
    pub airspeed: f64,
    pub heading_rad: f64,
    pub pitch_rad: f64,
}

impl WindSample {
    /// Returns true when all sample fields are finite and airspeed is non-negative.
    pub fn is_valid(&self) -> bool {
        self.ground_vel.iter().all(|v| v.is_finite())
            && self.airspeed.is_finite()
            && self.airspeed >= 0.0
            && self.heading_rad.is_finite()
            && self.pitch_rad.is_finite()
    }
}
