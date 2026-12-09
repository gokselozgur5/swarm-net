#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DtermBoostConfig {
    pub d_min: f64,
    pub d_max: f64,
    pub setpoint_thresh: f64,
    pub gyro_thresh: f64,
    pub smoothing_alpha: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DtermBoostError {
    NonFiniteInput,
    InvalidBounds,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DtermDynamicBoost {
    pub(crate) config: DtermBoostConfig,
    pub(crate) current_gain: f64,
}

impl DtermDynamicBoost {
    pub fn new(config: DtermBoostConfig) -> Result<Self, DtermBoostError> {
        let vals = [
            config.d_min,
            config.d_max,
            config.setpoint_thresh,
            config.gyro_thresh,
            config.smoothing_alpha,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(DtermBoostError::NonFiniteInput);
        }
        if config.d_min < 0.0
            || config.d_max < config.d_min
            || config.setpoint_thresh <= 0.0
            || config.gyro_thresh <= 0.0
            || config.smoothing_alpha <= 0.0
            || config.smoothing_alpha > 1.0
        {
            return Err(DtermBoostError::InvalidBounds);
        }
        Ok(Self {
            config,
            current_gain: config.d_min,
        })
    }

    pub fn current_gain(&self) -> f64 {
        self.current_gain
    }

    pub fn reset(&mut self) {
        self.current_gain = self.config.d_min;
    }

    pub fn update(&mut self, setpoint_rate: f64, gyro_rate: f64) -> Result<f64, DtermBoostError> {
        if !setpoint_rate.is_finite() || !gyro_rate.is_finite() {
            return Err(DtermBoostError::NonFiniteInput);
        }
        let sp_activity = (setpoint_rate.abs() / self.config.setpoint_thresh).clamp(0.0, 1.0);
        let gyro_activity = (gyro_rate.abs() / self.config.gyro_thresh).clamp(0.0, 1.0);
        let activity = sp_activity.max(gyro_activity);
        let target_gain = self.config.d_min + activity * (self.config.d_max - self.config.d_min);
        self.current_gain += self.config.smoothing_alpha * (target_gain - self.current_gain);
        Ok(self.current_gain)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_cfg() -> DtermBoostConfig {
        DtermBoostConfig {
            d_min: 20.0,
            d_max: 40.0,
            setpoint_thresh: 100.0,
            gyro_thresh: 50.0,
            smoothing_alpha: 0.5,
        }
    }

    #[test]
    fn rejects_invalid_config() {
        let mut cfg = default_cfg();
        cfg.d_max = 10.0;
        assert_eq!(
            DtermDynamicBoost::new(cfg),
            Err(DtermBoostError::InvalidBounds)
        );
        cfg.d_max = f64::NAN;
        assert_eq!(
            DtermDynamicBoost::new(cfg),
            Err(DtermBoostError::NonFiniteInput)
        );
    }

    #[test]
    fn rejects_non_finite_update_inputs() {
        let mut boost = DtermDynamicBoost::new(default_cfg()).unwrap();
        assert_eq!(
            boost.update(f64::NAN, 0.0),
            Err(DtermBoostError::NonFiniteInput)
        );
        assert_eq!(
            boost.update(0.0, f64::INFINITY),
            Err(DtermBoostError::NonFiniteInput)
        );
    }

    #[test]
    fn scales_and_smooths_gain_on_activity() {
        let mut boost = DtermDynamicBoost::new(default_cfg()).unwrap();
        let g1 = boost.update(100.0, 0.0).unwrap();
        assert!((g1 - 30.0).abs() < 1e-9);
        let g2 = boost.update(0.0, 50.0).unwrap();
        assert!((g2 - 35.0).abs() < 1e-9);
        boost.reset();
        assert!((boost.current_gain() - 20.0).abs() < 1e-9);
    }
}
