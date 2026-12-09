//! 1D Kalman filter for noisy RF RSSI smoothing and fade-margin alerting.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RssiKalmanConfig {
    pub process_noise: f64,
    pub measurement_noise: f64,
    pub initial_estimate_dbm: f64,
    pub initial_variance: f64,
    pub fade_margin_threshold_dbm: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RssiKalmanError {
    NonFiniteInput,
    NegativeVariance,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RssiEstimate {
    pub rssi_dbm: f64,
    pub variance: f64,
    pub fade_alert: bool,
}

#[derive(Debug, Clone)]
pub struct RssiKalmanSmoother {
    config: RssiKalmanConfig,
    estimate_dbm: f64,
    variance: f64,
}

impl RssiKalmanSmoother {
    pub fn new(config: RssiKalmanConfig) -> Result<Self, RssiKalmanError> {
        if !config.process_noise.is_finite()
            || !config.measurement_noise.is_finite()
            || !config.initial_estimate_dbm.is_finite()
            || !config.initial_variance.is_finite()
            || !config.fade_margin_threshold_dbm.is_finite()
        {
            return Err(RssiKalmanError::NonFiniteInput);
        }
        if config.process_noise < 0.0
            || config.measurement_noise <= 0.0
            || config.initial_variance < 0.0
        {
            return Err(RssiKalmanError::NegativeVariance);
        }
        Ok(Self {
            estimate_dbm: config.initial_estimate_dbm,
            variance: config.initial_variance,
            config,
        })
    }

    pub fn update(&mut self, measurement_dbm: f64) -> Result<RssiEstimate, RssiKalmanError> {
        if !measurement_dbm.is_finite() {
            return Err(RssiKalmanError::NonFiniteInput);
        }
        let predicted_variance = self.variance + self.config.process_noise;
        let kalman_gain = predicted_variance / (predicted_variance + self.config.measurement_noise);
        self.estimate_dbm += kalman_gain * (measurement_dbm - self.estimate_dbm);
        self.variance = (1.0 - kalman_gain) * predicted_variance;
        Ok(self.current())
    }

    pub fn current(&self) -> RssiEstimate {
        RssiEstimate {
            rssi_dbm: self.estimate_dbm,
            variance: self.variance,
            fade_alert: self.estimate_dbm < self.config.fade_margin_threshold_dbm,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_config() -> RssiKalmanConfig {
        RssiKalmanConfig {
            process_noise: 0.5,
            measurement_noise: 4.0,
            initial_estimate_dbm: -70.0,
            initial_variance: 2.0,
            fade_margin_threshold_dbm: -80.0,
        }
    }

    #[test]
    fn rejects_invalid_configs_and_inputs() {
        let mut bad = default_config();
        bad.process_noise = -0.1;
        assert_eq!(
            RssiKalmanSmoother::new(bad).unwrap_err(),
            RssiKalmanError::NegativeVariance
        );

        bad.process_noise = f64::NAN;
        assert_eq!(
            RssiKalmanSmoother::new(bad).unwrap_err(),
            RssiKalmanError::NonFiniteInput
        );

        let mut smoother = RssiKalmanSmoother::new(default_config()).unwrap();
        assert_eq!(
            smoother.update(f64::INFINITY).unwrap_err(),
            RssiKalmanError::NonFiniteInput
        );
    }

    #[test]
    fn smooths_noisy_rssi_and_triggers_fade_alert() {
        let mut smoother = RssiKalmanSmoother::new(default_config()).unwrap();
        for _ in 0..10 {
            let est = smoother.update(-85.0).unwrap();
            assert!(est.rssi_dbm <= -70.0);
        }
        let final_est = smoother.current();
        assert!(final_est.fade_alert);
        assert!(final_est.rssi_dbm < -80.0);
        assert!(final_est.variance < 2.0);
    }
}
