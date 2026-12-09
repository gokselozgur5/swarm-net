//! Tilt-compensated sonar/laser rangefinder AGL spike-rejecting median filter.

use std::collections::VecDeque;

#[derive(Debug, Clone, PartialEq)]
pub struct SonarAglConfig {
    pub window_size: usize,
    pub min_range_m: f64,
    pub max_range_m: f64,
    pub max_tilt_rad: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SonarAglOutput {
    pub raw_slant_m: f64,
    pub median_slant_m: f64,
    pub agl_m: f64,
    pub valid: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub enum SonarAglError {
    InvalidWindowSize,
    InvalidRangeBounds,
    InvalidMaxTilt,
    NonFiniteInput,
}

#[derive(Debug, Clone)]
pub struct SonarAglFilter {
    config: SonarAglConfig,
    window: VecDeque<f64>,
}

impl SonarAglFilter {
    pub fn new(config: SonarAglConfig) -> Result<Self, SonarAglError> {
        if config.window_size == 0 {
            return Err(SonarAglError::InvalidWindowSize);
        }
        if !config.min_range_m.is_finite()
            || !config.max_range_m.is_finite()
            || config.min_range_m < 0.0
            || config.min_range_m >= config.max_range_m
        {
            return Err(SonarAglError::InvalidRangeBounds);
        }
        if !config.max_tilt_rad.is_finite()
            || config.max_tilt_rad <= 0.0
            || config.max_tilt_rad >= std::f64::consts::FRAC_PI_2
        {
            return Err(SonarAglError::InvalidMaxTilt);
        }
        Ok(Self {
            window: VecDeque::with_capacity(config.window_size),
            config,
        })
    }

    pub fn reset(&mut self) {
        self.window.clear();
    }

    pub fn update(
        &mut self,
        slant_m: f64,
        roll_rad: f64,
        pitch_rad: f64,
    ) -> Result<SonarAglOutput, SonarAglError> {
        if !slant_m.is_finite() || !roll_rad.is_finite() || !pitch_rad.is_finite() {
            return Err(SonarAglError::NonFiniteInput);
        }
        if self.window.len() == self.config.window_size {
            self.window.pop_front();
        }
        self.window.push_back(slant_m);

        let mut sorted: Vec<f64> = self.window.iter().copied().collect();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let mid = sorted.len() / 2;
        let median_slant_m = if sorted.len() % 2 == 1 {
            sorted[mid]
        } else {
            0.5 * (sorted[mid - 1] + sorted[mid])
        };

        let cos_tilt = roll_rad.cos() * pitch_rad.cos();
        let agl_m = median_slant_m * cos_tilt;
        let in_range = slant_m >= self.config.min_range_m && slant_m <= self.config.max_range_m;
        let tilt_ok = roll_rad.abs() <= self.config.max_tilt_rad
            && pitch_rad.abs() <= self.config.max_tilt_rad
            && cos_tilt > 0.0;

        Ok(SonarAglOutput {
            raw_slant_m: slant_m,
            median_slant_m,
            agl_m,
            valid: in_range && tilt_ok,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg(window_size: usize) -> SonarAglConfig {
        SonarAglConfig {
            window_size,
            min_range_m: 0.2,
            max_range_m: 12.0,
            max_tilt_rad: 0.5,
        }
    }

    #[test]
    fn rejects_invalid_config_and_non_finite_inputs() {
        assert_eq!(
            SonarAglFilter::new(cfg(0)).unwrap_err(),
            SonarAglError::InvalidWindowSize
        );
        let mut f = SonarAglFilter::new(cfg(3)).unwrap();
        assert_eq!(
            f.update(f64::NAN, 0.0, 0.0).unwrap_err(),
            SonarAglError::NonFiniteInput
        );
    }

    #[test]
    fn rejects_spike_and_applies_tilt_cosine_projection() {
        let mut f = SonarAglFilter::new(cfg(3)).unwrap();
        f.update(4.0, 0.0, 0.0).unwrap();
        f.update(25.0, 0.0, 0.0).unwrap();
        let out = f.update(4.0, 0.3, 0.2).unwrap();
        assert!((out.median_slant_m - 4.0).abs() < 1e-9);
        assert!((out.agl_m - 4.0 * 0.3_f64.cos() * 0.2_f64.cos()).abs() < 1e-9);
        assert!(out.valid);
    }

    #[test]
    fn flags_out_of_range_and_excess_tilt() {
        let mut f = SonarAglFilter::new(cfg(2)).unwrap();
        assert!(!f.update(0.1, 0.0, 0.0).unwrap().valid);
        assert!(!f.update(2.0, 0.8, 0.0).unwrap().valid);
        f.reset();
        assert!(f.update(2.0, 0.1, 0.1).unwrap().valid);
    }
}
