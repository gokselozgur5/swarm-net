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
