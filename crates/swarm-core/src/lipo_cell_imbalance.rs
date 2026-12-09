//! Multi-cell LiPo pack voltage imbalance and internal-resistance health guard.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CellHealthSeverity {
    Healthy,
    Warning,
    Critical,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CellImbalanceConfig {
    pub warn_delta_v: f64,
    pub crit_delta_v: f64,
    pub warn_ir_drift_ratio: f64,
    pub crit_ir_drift_ratio: f64,
}

impl Default for CellImbalanceConfig {
    fn default() -> Self {
        Self {
            warn_delta_v: 0.05,
            crit_delta_v: 0.12,
            warn_ir_drift_ratio: 0.25,
            crit_ir_drift_ratio: 0.50,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CellImbalanceReport {
    pub cell_count: usize,
    pub min_v: f64,
    pub max_v: f64,
    pub mean_v: f64,
    pub delta_v: f64,
    pub weakest_cell_idx: usize,
    pub max_ir_drift_ratio: f64,
    pub severity: CellHealthSeverity,
}

pub(crate) fn validate_inputs(
    voltages_v: &[f64],
    ir_mohm: Option<&[f64]>,
    cfg: &CellImbalanceConfig,
) -> Result<(), &'static str> {
    if voltages_v.is_empty() {
        return Err("cell voltages must not be empty");
    }
    if voltages_v.iter().any(|v| !v.is_finite() || *v <= 0.0) {
        return Err("cell voltages must be finite and positive");
    }
    if !cfg.warn_delta_v.is_finite()
        || !cfg.crit_delta_v.is_finite()
        || cfg.warn_delta_v <= 0.0
        || cfg.crit_delta_v < cfg.warn_delta_v
    {
        return Err("invalid voltage delta thresholds");
    }
    if !cfg.warn_ir_drift_ratio.is_finite()
        || !cfg.crit_ir_drift_ratio.is_finite()
        || cfg.warn_ir_drift_ratio <= 0.0
        || cfg.crit_ir_drift_ratio < cfg.warn_ir_drift_ratio
    {
        return Err("invalid IR drift thresholds");
    }
    if let Some(ir) = ir_mohm {
        if ir.len() != voltages_v.len() {
            return Err("IR slice length must match cell voltage count");
        }
        if ir.iter().any(|r| !r.is_finite() || *r <= 0.0) {
            return Err("IR values must be finite and positive");
        }
    }
    Ok(())
}

pub fn analyze_pack(
    voltages_v: &[f64],
    ir_mohm: Option<&[f64]>,
    cfg: &CellImbalanceConfig,
) -> Result<CellImbalanceReport, &'static str> {
    validate_inputs(voltages_v, ir_mohm, cfg)?;
    let (mut min_v, mut max_v, mut sum_v, mut weakest_idx) =
        (voltages_v[0], voltages_v[0], 0.0, 0usize);
    for (idx, &v) in voltages_v.iter().enumerate() {
        if v < min_v {
            min_v = v;
            weakest_idx = idx;
        }
        if v > max_v {
            max_v = v;
        }
        sum_v += v;
    }
    let delta_v = max_v - min_v;
    let mean_v = sum_v / voltages_v.len() as f64;
    let max_ir_drift_ratio = match ir_mohm {
        Some(ir) => {
            let min_ir = ir.iter().copied().fold(f64::INFINITY, f64::min);
            let max_ir = ir.iter().copied().fold(0.0_f64, f64::max);
            (max_ir - min_ir) / min_ir
        }
        None => 0.0,
    };
    let severity = if delta_v >= cfg.crit_delta_v || max_ir_drift_ratio >= cfg.crit_ir_drift_ratio {
        CellHealthSeverity::Critical
    } else if delta_v >= cfg.warn_delta_v || max_ir_drift_ratio >= cfg.warn_ir_drift_ratio {
        CellHealthSeverity::Warning
    } else {
        CellHealthSeverity::Healthy
    };
    Ok(CellImbalanceReport {
        cell_count: voltages_v.len(),
        min_v,
        max_v,
        mean_v,
        delta_v,
        weakest_cell_idx: weakest_idx,
        max_ir_drift_ratio,
        severity,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_healthy_and_weakest_cell() {
        let cfg = CellImbalanceConfig::default();
        let rep =
            analyze_pack(&[3.85, 3.83, 3.84, 3.86], Some(&[4.0, 4.2, 4.1, 4.0]), &cfg).unwrap();
        assert_eq!(rep.weakest_cell_idx, 1);
        assert_eq!(rep.severity, CellHealthSeverity::Healthy);
        assert!((rep.delta_v - 0.03).abs() < 1e-9);
    }

    #[test]
    fn test_warning_and_critical_thresholds() {
        let cfg = CellImbalanceConfig::default();
        let warn = analyze_pack(&[3.80, 3.86, 3.82], None, &cfg).unwrap();
        assert_eq!(warn.severity, CellHealthSeverity::Warning);
        let crit = analyze_pack(&[3.70, 3.85, 3.82], None, &cfg).unwrap();
        assert_eq!(crit.severity, CellHealthSeverity::Critical);
        let ir_crit = analyze_pack(&[3.85, 3.85], Some(&[4.0, 6.5]), &cfg).unwrap();
        assert_eq!(ir_crit.severity, CellHealthSeverity::Critical);
    }

    #[test]
    fn test_invalid_inputs_rejected() {
        let cfg = CellImbalanceConfig::default();
        assert!(analyze_pack(&[], None, &cfg).is_err());
        assert!(analyze_pack(&[3.8, f64::NAN], None, &cfg).is_err());
        assert!(analyze_pack(&[3.8, 3.8], Some(&[4.0]), &cfg).is_err());
        let bad = CellImbalanceConfig {
            warn_delta_v: 0.2,
            crit_delta_v: 0.1,
            ..cfg
        };
        assert!(analyze_pack(&[3.8, 3.8], None, &bad).is_err());
    }
}
