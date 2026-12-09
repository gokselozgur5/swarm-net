//! Multi-cell LiPo pack voltage imbalance detector and passive bleed balancer.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BalancerConfig {
    pub imbalance_threshold_v: f64,
    pub min_balance_voltage_v: f64,
    pub critical_delta_v: f64,
}

impl Default for BalancerConfig {
    fn default() -> Self {
        Self {
            imbalance_threshold_v: 0.030,
            min_balance_voltage_v: 3.80,
            critical_delta_v: 0.100,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BalanceStatus {
    Balanced,
    Balancing,
    CriticalImbalance,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BalanceReport {
    pub min_v: f64,
    pub max_v: f64,
    pub delta_v: f64,
    pub status: BalanceStatus,
    pub bleed_mask: Vec<bool>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BalancerError {
    EmptyPack,
    InvalidVoltage(usize),
}

pub fn validate_voltages(voltages: &[f64]) -> Result<(), BalancerError> {
    if voltages.is_empty() {
        return Err(BalancerError::EmptyPack);
    }
    for (idx, &v) in voltages.iter().enumerate() {
        if !v.is_finite() || v <= 0.0 {
            return Err(BalancerError::InvalidVoltage(idx));
        }
    }
    Ok(())
}
