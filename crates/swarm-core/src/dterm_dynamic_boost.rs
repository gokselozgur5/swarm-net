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
        let target_gain =
            self.config.d_min + activity * (self.config.d_max - self.config.d_min);
        self.current_gain += self.config.smoothing_alpha * (target_gain - self.current_gain);
        Ok(self.current_gain)
    }
}
