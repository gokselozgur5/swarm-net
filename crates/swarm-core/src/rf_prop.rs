//! RF propagation and link budget primitives.

/// RF path loss propagation model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RfModel {
    /// Free-space path loss (FSPL).
    FreeSpace,
    /// Log-distance path loss with reference distance (m) and exponent.
    LogDistance { ref_dist_m: f64, exponent: f64 },
}

/// Configuration for an RF communication link.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RfLinkConfig {
    pub tx_power_dbm: f64,
    pub tx_gain_dbi: f64,
    pub rx_gain_dbi: f64,
    pub freq_mhz: f64,
    pub noise_floor_dbm: f64,
    pub min_snr_db: f64,
    pub model: RfModel,
}

/// Computed link budget metrics at a given distance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RfLinkBudget {
    pub path_loss_db: f64,
    pub rx_power_dbm: f64,
    pub snr_db: f64,
    pub margin_db: f64,
    pub viable: bool,
}

/// Computes free-space path loss in dB for distance (m) and frequency (MHz).
pub fn free_space_path_loss_db(distance_m: f64, freq_mhz: f64) -> f64 {
    if !distance_m.is_finite() || distance_m < 0.0 || !freq_mhz.is_finite() || freq_mhz <= 0.0 {
        return f64::NAN;
    }
    let d = distance_m.max(1e-3);
    let f = freq_mhz.max(1e-3);
    20.0 * d.log10() + 20.0 * f.log10() - 27.55
}

/// Computes log-distance path loss in dB.
pub fn log_distance_path_loss_db(
    distance_m: f64,
    freq_mhz: f64,
    ref_dist_m: f64,
    exponent: f64,
) -> f64 {
    if !distance_m.is_finite()
        || distance_m < 0.0
        || !freq_mhz.is_finite()
        || freq_mhz <= 0.0
        || !ref_dist_m.is_finite()
        || ref_dist_m <= 0.0
        || !exponent.is_finite()
    {
        return f64::NAN;
    }
    let d0 = ref_dist_m.max(1e-3);
    let d = distance_m.max(d0);
    let pl0 = free_space_path_loss_db(d0, freq_mhz);
    pl0 + 10.0 * exponent * (d / d0).log10()
}

/// Computes path loss in dB for the configured RF model.
pub fn path_loss_db(distance_m: f64, cfg: &RfLinkConfig) -> f64 {
    match cfg.model {
        RfModel::FreeSpace => free_space_path_loss_db(distance_m, cfg.freq_mhz),
        RfModel::LogDistance {
            ref_dist_m,
            exponent,
        } => log_distance_path_loss_db(distance_m, cfg.freq_mhz, ref_dist_m, exponent),
    }
}

/// Evaluates the full RF link budget at the given distance in meters.
pub fn evaluate_link_budget(distance_m: f64, cfg: &RfLinkConfig) -> RfLinkBudget {
    let pl = path_loss_db(distance_m, cfg);
    let rx_power_dbm = cfg.tx_power_dbm + cfg.tx_gain_dbi + cfg.rx_gain_dbi - pl;
    let snr_db = rx_power_dbm - cfg.noise_floor_dbm;
    let margin_db = snr_db - cfg.min_snr_db;
    RfLinkBudget {
        path_loss_db: pl,
        rx_power_dbm,
        snr_db,
        margin_db,
        viable: margin_db >= 0.0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fspl_increases_with_distance() {
        let near = free_space_path_loss_db(100.0, 2400.0);
        let far = free_space_path_loss_db(1000.0, 2400.0);
        assert!((far - near - 20.0).abs() < 1e-6);
    }

    #[test]
    fn log_distance_clamps_below_ref_dist() {
        let at_ref = log_distance_path_loss_db(1.0, 915.0, 1.0, 3.0);
        let below_ref = log_distance_path_loss_db(0.1, 915.0, 1.0, 3.0);
        assert!((at_ref - below_ref).abs() < 1e-9);
    }

    #[test]
    fn link_budget_viability() {
        let cfg = RfLinkConfig {
            tx_power_dbm: 20.0,
            tx_gain_dbi: 2.0,
            rx_gain_dbi: 2.0,
            freq_mhz: 2400.0,
            noise_floor_dbm: -95.0,
            min_snr_db: 10.0,
            model: RfModel::FreeSpace,
        };
        assert!(evaluate_link_budget(100.0, &cfg).viable);
        assert!(!evaluate_link_budget(50_000.0, &cfg).viable);
    }

    #[test]
    fn invalid_distance_or_frequency_is_not_viable() {
        let base = RfLinkConfig {
            tx_power_dbm: 20.0,
            tx_gain_dbi: 2.0,
            rx_gain_dbi: 2.0,
            freq_mhz: 2400.0,
            noise_floor_dbm: -95.0,
            min_snr_db: 10.0,
            model: RfModel::FreeSpace,
        };
        let log_cfg = RfLinkConfig {
            model: RfModel::LogDistance {
                ref_dist_m: 1.0,
                exponent: 3.0,
            },
            ..base
        };

        for dist in [f64::NAN, -100.0, f64::INFINITY, f64::NEG_INFINITY] {
            let fs = evaluate_link_budget(dist, &base);
            assert!(!fs.viable, "free-space distance {dist} must not be viable");
            let ld = evaluate_link_budget(dist, &log_cfg);
            assert!(!ld.viable, "log-distance {dist} must not be viable");
        }

        for freq in [f64::NAN, 0.0, -2400.0, f64::INFINITY] {
            let bad_freq = RfLinkConfig {
                freq_mhz: freq,
                ..base
            };
            let res = evaluate_link_budget(5000.0, &bad_freq);
            assert!(!res.viable, "freq_mhz {freq} must not be viable");
        }
    }
}
