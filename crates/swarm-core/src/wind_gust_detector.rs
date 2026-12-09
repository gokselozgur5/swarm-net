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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_samples() {
        let mut bad_win = WindGustConfig::default();
        bad_win.window_size = 0;
        assert_eq!(
            WindGustDetector::new(bad_win).unwrap_err(),
            WindGustError::InvalidWindowSize
        );

        let mut bad_thr = WindGustConfig::default();
        bad_thr.gust_factor_threshold = 1.0;
        assert_eq!(
            WindGustDetector::new(bad_thr).unwrap_err(),
            WindGustError::InvalidThreshold
        );

        let mut det = WindGustDetector::new(WindGustConfig::default()).unwrap();
        assert_eq!(
            det.update(f64::NAN).unwrap_err(),
            WindGustError::InvalidSample
        );
        assert_eq!(det.update(-0.1).unwrap_err(), WindGustError::InvalidSample);
    }

    #[test]
    fn detects_sustained_gust_and_latches() {
        let cfg = WindGustConfig {
            window_size: 4,
            gust_factor_threshold: 1.5,
            turbulence_threshold: 0.3,
            sustain_count: 2,
        };
        let mut det = WindGustDetector::new(cfg).unwrap();
        for &s in &[4.0, 4.0, 4.0] {
            let st = det.update(s).unwrap();
            assert!(!st.is_gusting);
            assert!(!st.alert_latched);
        }
        let st1 = det.update(12.0).unwrap();
        assert!(st1.is_gusting);
        assert!(!st1.alert_latched);

        let st2 = det.update(12.0).unwrap();
        assert!(st2.is_gusting);
        assert!(st2.alert_latched);

        det.clear_latch();
        let st3 = det.update(4.0).unwrap();
        assert!(!st3.alert_latched);
    }
}
