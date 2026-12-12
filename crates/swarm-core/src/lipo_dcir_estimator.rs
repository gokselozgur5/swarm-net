//! Load-step DC internal resistance (DCIR) estimator and power-fade health tracker.

/// Health classification for a UAV LiPo pack based on DCIR growth ratio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DcirHealthState {
    Nominal,
    Degraded,
    Critical,
}

/// Configuration for [`LipoDcirEstimator`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LipoDcirConfig {
    pub baseline_dcir_ohm: f64,
    pub ewma_alpha: f64,
    pub min_delta_i_a: f64,
    pub degraded_ratio: f64,
    pub critical_ratio: f64,
}

impl Default for LipoDcirConfig {
    fn default() -> Self {
        Self {
            baseline_dcir_ohm: 0.025,
            ewma_alpha: 0.25,
            min_delta_i_a: 2.0,
            degraded_ratio: 1.5,
            critical_ratio: 2.0,
        }
    }
}

/// Snapshot of the current DCIR estimate and pack health.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LipoDcirSnapshot {
    pub dcir_ohm: f64,
    pub baseline_ratio: f64,
    pub health: DcirHealthState,
    pub sample_count: usize,
}

/// Estimates LiPo pack DCIR from load-step voltage and current deltas.
#[derive(Debug, Clone)]
pub struct LipoDcirEstimator {
    config: LipoDcirConfig,
    ewma_dcir_ohm: Option<f64>,
    sample_count: usize,
}

impl LipoDcirEstimator {
    /// Creates a new estimator with the given configuration.
    pub fn new(config: LipoDcirConfig) -> Self {
        Self {
            config,
            ewma_dcir_ohm: None,
            sample_count: 0,
        }
    }

    fn valid_step(&self, delta_v: f64, delta_i: f64) -> Option<f64> {
        if !delta_v.is_finite() || !delta_i.is_finite() {
            return None;
        }
        if delta_i.abs() < self.config.min_delta_i_a {
            return None;
        }
        let r = (delta_v / delta_i).abs();
        if r.is_finite() {
            Some(r)
        } else {
            None
        }
    }

    /// Updates the EWMA DCIR estimate with a new load step and returns the snapshot if valid.
    pub fn update(&mut self, delta_v: f64, delta_i: f64) -> Option<LipoDcirSnapshot> {
        let cfg = self.config;
        if !cfg.baseline_dcir_ohm.is_finite()
            || !cfg.ewma_alpha.is_finite()
            || !cfg.min_delta_i_a.is_finite()
            || !cfg.degraded_ratio.is_finite()
            || !cfg.critical_ratio.is_finite()
        {
            return None;
        }
        let r_sample = self.valid_step(delta_v, delta_i)?;
        let alpha = self.config.ewma_alpha.clamp(0.0, 1.0);
        let next = match self.ewma_dcir_ohm {
            Some(prev) => alpha * r_sample + (1.0 - alpha) * prev,
            None => r_sample,
        };
        self.ewma_dcir_ohm = Some(next);
        self.sample_count += 1;
        self.snapshot()
    }

    /// Returns the current DCIR snapshot, or `None` if no valid load step was observed yet.
    pub fn snapshot(&self) -> Option<LipoDcirSnapshot> {
        let dcir_ohm = self.ewma_dcir_ohm?;
        let base = self.config.baseline_dcir_ohm.max(1e-9);
        let baseline_ratio = dcir_ohm / base;
        Some(LipoDcirSnapshot {
            dcir_ohm,
            baseline_ratio,
            health: self.classify_health(baseline_ratio),
            sample_count: self.sample_count,
        })
    }

    fn classify_health(&self, ratio: f64) -> DcirHealthState {
        if ratio >= self.config.critical_ratio {
            DcirHealthState::Critical
        } else if ratio >= self.config.degraded_ratio {
            DcirHealthState::Degraded
        } else {
            DcirHealthState::Nominal
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_and_small_steps() {
        let mut est = LipoDcirEstimator::new(LipoDcirConfig::default());
        assert!(est.snapshot().is_none());
        assert!(est.update(f64::NAN, 10.0).is_none());
        assert!(est.update(0.5, f64::INFINITY).is_none());
        assert!(est.update(0.1, 1.5).is_none());
        assert!(est.snapshot().is_none());
    }

    #[test]
    fn tracks_ewma_and_classifies_health_fade() {
        let cfg = LipoDcirConfig {
            baseline_dcir_ohm: 0.020,
            ewma_alpha: 0.5,
            min_delta_i_a: 2.0,
            degraded_ratio: 1.5,
            critical_ratio: 2.0,
        };
        let mut est = LipoDcirEstimator::new(cfg);

        let s1 = est.update(-0.20, 10.0).unwrap();
        assert!((s1.dcir_ohm - 0.020).abs() < 1e-9);
        assert_eq!(s1.health, DcirHealthState::Nominal);

        let s2 = est.update(-0.40, 10.0).unwrap();
        assert!((s2.dcir_ohm - 0.030).abs() < 1e-9);
        assert_eq!(s2.health, DcirHealthState::Degraded);

        let s3 = est.update(-0.50, 10.0).unwrap();
        assert!((s3.dcir_ohm - 0.040).abs() < 1e-9);
        assert_eq!(s3.health, DcirHealthState::Critical);
        assert_eq!(s3.sample_count, 3);
    }

    #[test]
    fn rejects_non_finite_config() {
        let mut tiny = LipoDcirEstimator::new(LipoDcirConfig {
            min_delta_i_a: f64::NAN,
            ..LipoDcirConfig::default()
        });
        assert_eq!(tiny.update(0.05, 0.1), None);

        let mut ratios = LipoDcirEstimator::new(LipoDcirConfig {
            degraded_ratio: f64::NAN,
            critical_ratio: f64::NAN,
            ..LipoDcirConfig::default()
        });
        assert_eq!(ratios.update(-0.5, 4.0), None);

        let mut alpha = LipoDcirEstimator::new(LipoDcirConfig {
            ewma_alpha: f64::NAN,
            ..LipoDcirConfig::default()
        });
        assert_eq!(alpha.update(-0.1, 4.0), None);

        let mut baseline = LipoDcirEstimator::new(LipoDcirConfig {
            baseline_dcir_ohm: f64::NAN,
            ..LipoDcirConfig::default()
        });
        assert_eq!(baseline.update(-0.5, 4.0), None);
    }
}
