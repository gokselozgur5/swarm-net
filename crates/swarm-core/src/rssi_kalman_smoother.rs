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
}
