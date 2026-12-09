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
