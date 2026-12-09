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

/// Estimated 3D wind vector state and per-axis variance.
#[derive(Debug, Clone, Copy)]
pub struct WindState {
    pub wind: [f64; 3],
    pub variance: [f64; 3],
    pub sample_count: u64,
}

/// 2D/3D wind vector estimator combining EKF variance tracking and EMA smoothing.
#[derive(Debug, Clone)]
pub struct WindEstimatorEkf {
    config: WindConfig,
    state: WindState,
}

impl WindEstimatorEkf {
    /// Creates a new estimator with the given configuration.
    pub fn new(config: WindConfig) -> Self {
        Self {
            config,
            state: WindState {
                wind: [0.0; 3],
                variance: [1.0; 3],
                sample_count: 0,
            },
        }
    }

    /// Updates the wind estimate with a new measurement; returns `None` on invalid input.
    pub fn update(&mut self, sample: WindSample) -> Option<[f64; 3]> {
        if !self.config.is_valid() || !sample.is_valid() {
            return None;
        }
        let cp = sample.pitch_rad.cos();
        let air_vel = [
            sample.airspeed * cp * sample.heading_rad.cos(),
            sample.airspeed * cp * sample.heading_rad.sin(),
            sample.airspeed * sample.pitch_rad.sin(),
        ];
        for i in 0..3 {
            let obs = sample.ground_vel[i] - air_vel[i];
            let p_pred = self.state.variance[i] + self.config.process_noise;
            let k = p_pred / (p_pred + self.config.measurement_noise);
            let ekf_est = self.state.wind[i] + k * (obs - self.state.wind[i]);
            let blended = (1.0 - self.config.alpha) * ekf_est + self.config.alpha * obs;
            self.state.wind[i] =
                blended.clamp(-self.config.max_wind_speed, self.config.max_wind_speed);
            self.state.variance[i] = (1.0 - k) * p_pred;
        }
        self.state.sample_count += 1;
        Some(self.state.wind)
    }

    /// Returns the current wind state.
    pub fn state(&self) -> WindState {
        self.state
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn converges_to_constant_2d_wind() {
        let mut est = WindEstimatorEkf::new(WindConfig::default());
        let sample = WindSample {
            ground_vel: [15.0, 4.0, 0.0],
            airspeed: 10.0,
            heading_rad: 0.0,
            pitch_rad: 0.0,
        };
        let mut wind = [0.0; 3];
        for _ in 0..25 {
            wind = est.update(sample).unwrap();
        }
        assert!((wind[0] - 5.0).abs() < 0.05);
        assert!((wind[1] - 4.0).abs() < 0.05);
        assert!(wind[2].abs() < 0.05);
        assert_eq!(est.state().sample_count, 25);
    }

    #[test]
    fn rejects_non_finite_and_negative_airspeed() {
        let mut est = WindEstimatorEkf::new(WindConfig::default());
        let bad_nan = WindSample {
            ground_vel: [f64::NAN, 0.0, 0.0],
            airspeed: 10.0,
            heading_rad: 0.0,
            pitch_rad: 0.0,
        };
        assert!(est.update(bad_nan).is_none());
        let bad_neg = WindSample {
            ground_vel: [10.0, 0.0, 0.0],
            airspeed: -1.0,
            heading_rad: 0.0,
            pitch_rad: 0.0,
        };
        assert!(est.update(bad_neg).is_none());
    }

    #[test]
    fn clamps_wind_to_max_speed() {
        let cfg = WindConfig {
            max_wind_speed: 20.0,
            alpha: 1.0,
            ..WindConfig::default()
        };
        let mut est = WindEstimatorEkf::new(cfg);
        let sample = WindSample {
            ground_vel: [50.0, -50.0, 0.0],
            airspeed: 0.0,
            heading_rad: 0.0,
            pitch_rad: 0.0,
        };
        let wind = est.update(sample).unwrap();
        assert_eq!(wind[0], 20.0);
        assert_eq!(wind[1], -20.0);
    }
}
