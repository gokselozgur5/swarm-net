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
