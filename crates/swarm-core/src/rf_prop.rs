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
    let d0 = ref_dist_m.max(1e-3);
    let d = distance_m.max(d0);
    let pl0 = free_space_path_loss_db(d0, freq_mhz);
    pl0 + 10.0 * exponent * (d / d0).log10()
}
