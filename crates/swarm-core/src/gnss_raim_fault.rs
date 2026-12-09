//! GNSS RAIM pseudorange residual fault detection and exclusion.

/// Configuration for RAIM residual fault detection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RaimConfig {
    /// Chi-square / RMS test statistic threshold.
    pub threshold: f64,
    /// Minimum number of satellites required for fault detection.
    pub min_sats: usize,
}

impl Default for RaimConfig {
    fn default() -> Self {
        Self { threshold: 5.0, min_sats: 5 }
    }
}

/// Outcome of RAIM fault detection and single-satellite exclusion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RaimStatus {
    /// All residuals are within the integrity threshold.
    Clean,
    /// A single faulty satellite was identified and excluded.
    FaultDetected { excluded_prn: u8 },
    /// Fault persists even after single-satellite exclusion.
    Unrecoverable,
    /// Not enough valid satellites to perform RAIM.
    InsufficientSats,
}

/// Result of RAIM evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RaimResult {
    pub status: RaimStatus,
    pub sse: f64,
    pub test_statistic: f64,
    pub max_residual_prn: Option<u8>,
}

/// Validate input slices and configuration before RAIM evaluation.
pub fn validate_inputs(prns: &[u8], residuals: &[f64], cfg: &RaimConfig) -> Result<(), RaimStatus> {
    if prns.len() != residuals.len() || prns.len() < cfg.min_sats || cfg.min_sats < 5 {
        return Err(RaimStatus::InsufficientSats);
    }
    if !cfg.threshold.is_finite() || cfg.threshold <= 0.0 || residuals.iter().any(|r| !r.is_finite()) {
        return Err(RaimStatus::Unrecoverable);
    }
    Ok(())
}
