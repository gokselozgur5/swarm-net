#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AntiGravityConfig {
    pub gain: f64,
    pub cutoff_hz: f64,
    pub decay_hz: f64,
    pub max_boost: f64,
    pub threshold: f64,
}

impl Default for AntiGravityConfig {
    fn default() -> Self {
        Self {
            gain: 5.0,
            cutoff_hz: 15.0,
            decay_hz: 3.0,
            max_boost: 4.0,
            threshold: 0.02,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AntiGravityError {
    InvalidConfig,
    InvalidInput,
}

#[derive(Debug, Clone)]
pub struct AntiGravityBooster {
    config: AntiGravityConfig,
    prev_throttle: Option<f64>,
    hp_state: f64,
    boost_factor: f64,
}

impl AntiGravityBooster {
    pub fn new(config: AntiGravityConfig) -> Result<Self, AntiGravityError> {
        if !config.gain.is_finite()
            || config.gain < 0.0
            || !config.cutoff_hz.is_finite()
            || config.cutoff_hz <= 0.0
            || !config.decay_hz.is_finite()
            || config.decay_hz <= 0.0
            || !config.max_boost.is_finite()
            || config.max_boost < 1.0
            || !config.threshold.is_finite()
            || config.threshold < 0.0
        {
            return Err(AntiGravityError::InvalidConfig);
        }
        Ok(Self {
            config,
            prev_throttle: None,
            hp_state: 0.0,
            boost_factor: 1.0,
        })
    }

    pub fn reset(&mut self) {
        self.prev_throttle = None;
        self.hp_state = 0.0;
        self.boost_factor = 1.0;
    }

    pub fn current_boost(&self) -> f64 {
        self.boost_factor
    }

    pub fn update(&mut self, throttle: f64, dt_s: f64) -> Result<f64, AntiGravityError> {
        if !throttle.is_finite() || !dt_s.is_finite() || dt_s <= 0.0 {
            return Err(AntiGravityError::InvalidInput);
        }
        let Some(prev) = self.prev_throttle else {
            self.prev_throttle = Some(throttle);
            return Ok(self.boost_factor);
        };
        let rc = 1.0 / (2.0 * std::f64::consts::PI * self.config.cutoff_hz);
        let alpha = rc / (rc + dt_s);
        let hp = alpha * (self.hp_state + throttle - prev);
        self.hp_state = hp;
        self.prev_throttle = Some(throttle);

        let rate = hp.abs() / dt_s;
        let excess = (rate - self.config.threshold).max(0.0);
        let target = (1.0 + self.config.gain * excess).min(self.config.max_boost);

        if target >= self.boost_factor {
            self.boost_factor = target;
        } else {
            let decay = (-2.0 * std::f64::consts::PI * self.config.decay_hz * dt_s).exp();
            self.boost_factor = target + (self.boost_factor - target) * decay;
        }
        Ok(self.boost_factor)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_inputs() {
        let bad = AntiGravityConfig {
            cutoff_hz: 0.0,
            ..Default::default()
        };
        assert_eq!(
            AntiGravityBooster::new(bad).unwrap_err(),
            AntiGravityError::InvalidConfig
        );
        let mut b = AntiGravityBooster::new(AntiGravityConfig::default()).unwrap();
        assert_eq!(
            b.update(f64::NAN, 0.01).unwrap_err(),
            AntiGravityError::InvalidInput
        );
        assert_eq!(
            b.update(0.5, 0.0).unwrap_err(),
            AntiGravityError::InvalidInput
        );
    }

    #[test]
    fn steady_throttle_stays_unboosted_and_punch_boosts_then_decays() {
        let mut b = AntiGravityBooster::new(AntiGravityConfig::default()).unwrap();
        assert_eq!(b.update(0.3, 0.01).unwrap(), 1.0);
        assert_eq!(b.update(0.3, 0.01).unwrap(), 1.0);

        let boosted = b.update(0.9, 0.01).unwrap();
        assert!(boosted > 1.0 && boosted <= 4.0);

        let mut prev = boosted;
        for _ in 0..50 {
            prev = b.update(0.9, 0.01).unwrap();
        }
        assert!(prev < boosted && prev >= 1.0);
        b.reset();
        assert_eq!(b.current_boost(), 1.0);
    }
}
