//! Fossen integral line-of-sight (ILOS) path-following guidance law.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LosGuidanceConfig {
    pub lookahead_m: f64,
    pub kappa: f64,
    pub max_integral_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LosGuidanceError {
    NonFiniteInput,
    InvalidLookahead,
    InvalidGain,
    InvalidIntegralLimit,
    InvalidDt,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IlosGuidance {
    config: LosGuidanceConfig,
    y_int_m: f64,
}

impl IlosGuidance {
    pub fn new(config: LosGuidanceConfig) -> Result<Self, LosGuidanceError> {
        if !config.lookahead_m.is_finite()
            || !config.kappa.is_finite()
            || !config.max_integral_m.is_finite()
        {
            return Err(LosGuidanceError::NonFiniteInput);
        }
        if config.lookahead_m <= 0.0 {
            return Err(LosGuidanceError::InvalidLookahead);
        }
        if config.kappa < 0.0 {
            return Err(LosGuidanceError::InvalidGain);
        }
        if config.max_integral_m < 0.0 {
            return Err(LosGuidanceError::InvalidIntegralLimit);
        }
        Ok(Self {
            config,
            y_int_m: 0.0,
        })
    }

    pub fn validate_step(
        cross_track_m: f64,
        path_angle_rad: f64,
        dt_s: f64,
    ) -> Result<(), LosGuidanceError> {
        if !cross_track_m.is_finite() || !path_angle_rad.is_finite() || !dt_s.is_finite() {
            return Err(LosGuidanceError::NonFiniteInput);
        }
        if dt_s <= 0.0 {
            return Err(LosGuidanceError::InvalidDt);
        }
        Ok(())
    }

    pub fn integral_state(&self) -> f64 {
        self.y_int_m
    }

    pub fn reset(&mut self) {
        self.y_int_m = 0.0;
    }

    pub fn step(
        &mut self,
        cross_track_m: f64,
        path_angle_rad: f64,
        dt_s: f64,
    ) -> Result<f64, LosGuidanceError> {
        Self::validate_step(cross_track_m, path_angle_rad, dt_s)?;
        let delta = self.config.lookahead_m;
        let shifted = cross_track_m + self.config.kappa * self.y_int_m;
        let denom = delta * delta + shifted * shifted;
        let y_int_dot = (delta * cross_track_m) / denom;
        let raw_int = self.y_int_m + y_int_dot * dt_s;
        self.y_int_m = raw_int.clamp(-self.config.max_integral_m, self.config.max_integral_m);
        let los_angle = (cross_track_m + self.config.kappa * self.y_int_m).atan2(delta);
        Ok(wrap_pi(path_angle_rad - los_angle))
    }
}

pub fn wrap_pi(angle_rad: f64) -> f64 {
    (angle_rad + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> LosGuidanceConfig {
        LosGuidanceConfig {
            lookahead_m: 10.0,
            kappa: 0.5,
            max_integral_m: 4.0,
        }
    }

    #[test]
    fn rejects_invalid_config_and_step() {
        assert_eq!(
            IlosGuidance::new(LosGuidanceConfig {
                lookahead_m: 0.0,
                ..cfg()
            }),
            Err(LosGuidanceError::InvalidLookahead)
        );
        assert_eq!(
            IlosGuidance::new(LosGuidanceConfig {
                kappa: -0.1,
                ..cfg()
            }),
            Err(LosGuidanceError::InvalidGain)
        );
        assert_eq!(
            IlosGuidance::new(LosGuidanceConfig {
                max_integral_m: -1.0,
                ..cfg()
            }),
            Err(LosGuidanceError::InvalidIntegralLimit)
        );
        assert_eq!(
            IlosGuidance::new(LosGuidanceConfig {
                lookahead_m: f64::NAN,
                ..cfg()
            }),
            Err(LosGuidanceError::NonFiniteInput)
        );
        let mut g = IlosGuidance::new(cfg()).unwrap();
        assert_eq!(g.step(1.0, 0.0, 0.0), Err(LosGuidanceError::InvalidDt));
        assert_eq!(
            g.step(f64::INFINITY, 0.0, 0.1),
            Err(LosGuidanceError::NonFiniteInput)
        );
    }

    #[test]
    fn integral_update_anti_windup_and_reset() {
        let mut g = IlosGuidance::new(cfg()).unwrap();
        let chi0 = g.step(0.0, 0.5, 0.1).unwrap();
        assert!((chi0 - 0.5).abs() < 1e-12);
        for _ in 0..200 {
            let chi = g.step(20.0, 0.0, 0.5).unwrap();
            assert!(chi < 0.0);
        }
        assert!((g.integral_state() - 4.0).abs() < 1e-12);
        g.reset();
        assert_eq!(g.integral_state(), 0.0);
    }

    #[test]
    fn wrap_pi_next_below_minus_pi_stays_in_half_open_range() {
        let below = (-std::f64::consts::PI).next_down();
        let wrapped = wrap_pi(below);
        assert!(wrapped < std::f64::consts::PI);
        assert!(wrapped >= -std::f64::consts::PI);
        assert_eq!(wrap_pi(-std::f64::consts::PI), -std::f64::consts::PI);
    }
}
