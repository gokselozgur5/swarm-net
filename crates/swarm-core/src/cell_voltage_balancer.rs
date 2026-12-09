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

pub fn evaluate_pack_balance(
    voltages: &[f64],
    config: &BalancerConfig,
) -> Result<BalanceReport, BalancerError> {
    validate_voltages(voltages)?;
    let min_v = voltages.iter().copied().fold(f64::INFINITY, f64::min);
    let max_v = voltages.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let delta_v = max_v - min_v;

    let status = if delta_v >= config.critical_delta_v {
        BalanceStatus::CriticalImbalance
    } else if delta_v > config.imbalance_threshold_v && max_v >= config.min_balance_voltage_v {
        BalanceStatus::Balancing
    } else {
        BalanceStatus::Balanced
    };

    let bleed_mask = match status {
        BalanceStatus::Balanced => vec![false; voltages.len()],
        BalanceStatus::Balancing | BalanceStatus::CriticalImbalance => voltages
            .iter()
            .map(|&v| v - min_v > config.imbalance_threshold_v && v >= config.min_balance_voltage_v)
            .collect(),
    };

    Ok(BalanceReport {
        min_v,
        max_v,
        delta_v,
        status,
        bleed_mask,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_empty_and_invalid_voltages() {
        let cfg = BalancerConfig::default();
        assert_eq!(
            evaluate_pack_balance(&[], &cfg),
            Err(BalancerError::EmptyPack)
        );
        assert_eq!(
            evaluate_pack_balance(&[3.8, f64::NAN], &cfg),
            Err(BalancerError::InvalidVoltage(1))
        );
        assert_eq!(
            evaluate_pack_balance(&[0.0, 3.8], &cfg),
            Err(BalancerError::InvalidVoltage(0))
        );
    }

    #[test]
    fn balanced_pack_produces_no_bleed() {
        let cfg = BalancerConfig::default();
        let report = evaluate_pack_balance(&[4.10, 4.11, 4.12], &cfg).unwrap();
        assert_eq!(report.status, BalanceStatus::Balanced);
        assert_eq!(report.bleed_mask, vec![false, false, false]);
    }

    #[test]
    fn balancing_and_critical_masks_bleed_high_cells() {
        let cfg = BalancerConfig::default();
        let bal = evaluate_pack_balance(&[3.85, 3.90, 3.86], &cfg).unwrap();
        assert_eq!(bal.status, BalanceStatus::Balancing);
        assert_eq!(bal.bleed_mask, vec![false, true, false]);

        let crit = evaluate_pack_balance(&[3.70, 3.85, 3.92], &cfg).unwrap();
        assert_eq!(crit.status, BalanceStatus::CriticalImbalance);
        assert_eq!(crit.bleed_mask, vec![false, true, true]);
    }
}
