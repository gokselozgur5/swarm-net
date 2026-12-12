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
        Self {
            threshold: 5.0,
            min_sats: 5,
        }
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
    if !cfg.threshold.is_finite()
        || cfg.threshold <= 0.0
        || residuals.iter().any(|r| !r.is_finite())
    {
        return Err(RaimStatus::Unrecoverable);
    }
    Ok(())
}

fn compute_sse(residuals: &[f64], skip: Option<usize>) -> f64 {
    residuals
        .iter()
        .enumerate()
        .filter(|(i, _)| Some(*i) != skip)
        .map(|(_, r)| r * r)
        .sum()
}

fn test_stat(sse: f64, n: usize) -> f64 {
    (sse / (n.saturating_sub(4).max(1) as f64)).sqrt()
}

/// Run RAIM pseudorange residual fault detection and single-satellite exclusion.
pub fn detect_and_exclude(prns: &[u8], residuals: &[f64], cfg: &RaimConfig) -> RaimResult {
    if let Err(status) = validate_inputs(prns, residuals, cfg) {
        return RaimResult {
            status,
            sse: 0.0,
            test_statistic: 0.0,
            max_residual_prn: None,
        };
    }
    let n = residuals.len();
    let sse = compute_sse(residuals, None);
    let stat = test_stat(sse, n);
    let max_idx = residuals
        .iter()
        .enumerate()
        .max_by(|(i, a), (j, b)| a.abs().total_cmp(&b.abs()).then_with(|| j.cmp(i)))
        .map(|(i, _)| i)
        .unwrap_or(0);
    let max_prn = Some(prns[max_idx]);
    if stat <= cfg.threshold {
        return RaimResult {
            status: RaimStatus::Clean,
            sse,
            test_statistic: stat,
            max_residual_prn: max_prn,
        };
    }
    let sub_stat = test_stat(compute_sse(residuals, Some(max_idx)), n - 1);
    let status = if n - 1 >= 5 && sub_stat <= cfg.threshold {
        RaimStatus::FaultDetected {
            excluded_prn: prns[max_idx],
        }
    } else {
        RaimStatus::Unrecoverable
    };
    RaimResult {
        status,
        sse,
        test_statistic: stat,
        max_residual_prn: max_prn,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clean_residuals_pass() {
        let prns = [1, 2, 3, 4, 5, 6];
        let res = [0.5, -0.4, 0.3, -0.2, 0.1, -0.3];
        let out = detect_and_exclude(&prns, &res, &RaimConfig::default());
        assert_eq!(out.status, RaimStatus::Clean);
    }

    #[test]
    fn single_fault_is_excluded() {
        let prns = [1, 2, 3, 4, 5, 6];
        let res = [0.4, -0.3, 25.0, 0.2, -0.1, 0.3];
        let out = detect_and_exclude(&prns, &res, &RaimConfig::default());
        assert_eq!(out.status, RaimStatus::FaultDetected { excluded_prn: 3 });
    }

    #[test]
    fn multi_fault_is_unrecoverable() {
        let prns = [1, 2, 3, 4, 5, 6];
        let res = [0.2, 20.0, 25.0, 0.1, -0.2, 0.3];
        let out = detect_and_exclude(&prns, &res, &RaimConfig::default());
        assert_eq!(out.status, RaimStatus::Unrecoverable);
    }

    #[test]
    fn insufficient_sats_and_non_finite_guards() {
        let cfg = RaimConfig::default();
        assert_eq!(
            detect_and_exclude(&[1, 2, 3, 4], &[0.1; 4], &cfg).status,
            RaimStatus::InsufficientSats
        );
        assert_eq!(
            detect_and_exclude(&[1, 2, 3, 4, 5], &[0.1, f64::NAN, 0.1, 0.1, 0.1], &cfg).status,
            RaimStatus::Unrecoverable
        );
    }

    #[test]
    fn equal_abs_residual_keeps_lowest_index() {
        let prns = [1, 2, 3, 4, 5, 6, 7, 8];
        let res = [10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -10.0];
        let cfg = RaimConfig {
            threshold: 6.0,
            ..RaimConfig::default()
        };
        let out = detect_and_exclude(&prns, &res, &cfg);
        assert_eq!(out.status, RaimStatus::FaultDetected { excluded_prn: 1 });
        assert_eq!(out.max_residual_prn, Some(1));
    }
}
