use std::collections::VecDeque;

#[derive(Debug, Clone, PartialEq)]
pub enum WindGustError {
    InvalidWindowSize,
    InvalidThreshold,
    InvalidSample,
}

#[derive(Debug, Clone, PartialEq)]
pub struct WindGustConfig {
    pub window_size: usize,
    pub gust_factor_threshold: f64,
    pub turbulence_threshold: f64,
    pub sustain_count: usize,
}

impl Default for WindGustConfig {
    fn default() -> Self {
        Self {
            window_size: 10,
            gust_factor_threshold: 1.5,
            turbulence_threshold: 0.25,
            sustain_count: 3,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct WindGustStatus {
    pub mean_mps: f64,
    pub std_mps: f64,
    pub peak_mps: f64,
    pub gust_factor: f64,
    pub turbulence_intensity: f64,
    pub is_gusting: bool,
    pub alert_latched: bool,
}

#[derive(Debug, Clone)]
pub struct WindGustDetector {
    config: WindGustConfig,
    window: VecDeque<f64>,
    gust_streak: usize,
    alert_latched: bool,
}

impl WindGustDetector {
    pub fn new(config: WindGustConfig) -> Result<Self, WindGustError> {
        if config.window_size == 0 || config.sustain_count == 0 {
            return Err(WindGustError::InvalidWindowSize);
        }
        if !config.gust_factor_threshold.is_finite()
            || config.gust_factor_threshold <= 1.0
            || !config.turbulence_threshold.is_finite()
            || config.turbulence_threshold <= 0.0
        {
            return Err(WindGustError::InvalidThreshold);
        }
        Ok(Self {
            window: VecDeque::with_capacity(config.window_size),
            config,
            gust_streak: 0,
            alert_latched: false,
        })
    }

    pub fn validate_sample(speed_mps: f64) -> Result<f64, WindGustError> {
        if !speed_mps.is_finite() || speed_mps < 0.0 {
            return Err(WindGustError::InvalidSample);
        }
        Ok(speed_mps)
    }
}
