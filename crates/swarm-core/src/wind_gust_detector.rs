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

    pub fn update(&mut self, speed_mps: f64) -> Result<WindGustStatus, WindGustError> {
        let v = Self::validate_sample(speed_mps)?;
        if self.window.len() == self.config.window_size {
            self.window.pop_front();
        }
        self.window.push_back(v);

        let n = self.window.len() as f64;
        let mean_mps = self.window.iter().sum::<f64>() / n;
        let var = self
            .window
            .iter()
            .map(|x| (x - mean_mps).powi(2))
            .sum::<f64>()
            / n;
        let std_mps = var.sqrt();
        let peak_mps = self.window.iter().copied().fold(0.0_f64, f64::max);

        let (gust_factor, turbulence_intensity) = if mean_mps > 1e-9 {
            (peak_mps / mean_mps, std_mps / mean_mps)
        } else {
            (1.0, 0.0)
        };

        let is_gusting = gust_factor >= self.config.gust_factor_threshold
            || turbulence_intensity >= self.config.turbulence_threshold;
        if is_gusting {
            self.gust_streak += 1;
            if self.gust_streak >= self.config.sustain_count {
                self.alert_latched = true;
            }
        } else {
            self.gust_streak = 0;
        }

        Ok(WindGustStatus {
            mean_mps,
            std_mps,
            peak_mps,
            gust_factor,
            turbulence_intensity,
            is_gusting,
            alert_latched: self.alert_latched,
        })
    }

    pub fn reset(&mut self) {
        self.window.clear();
        self.gust_streak = 0;
        self.alert_latched = false;
    }

    pub fn clear_latch(&mut self) {
        self.alert_latched = false;
        self.gust_streak = 0;
    }
}
