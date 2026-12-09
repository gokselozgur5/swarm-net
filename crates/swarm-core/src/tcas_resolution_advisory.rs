//! Vertical TCAS resolution advisory solver for manned-aircraft intruders.

/// Vertical resolution advisory issued by the TCAS solver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TcasAdvisory {
    Clear,
    TrafficAdvisory,
    Climb,
    Descend,
    LevelOff,
}

/// Configuration thresholds for TCAS tau and vertical separation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TcasConfig {
    pub tau_ta_s: f64,
    pub tau_ra_s: f64,
    pub dmod_m: f64,
    pub zthr_m: f64,
}

impl Default for TcasConfig {
    fn default() -> Self {
        Self {
            tau_ta_s: 35.0,
            tau_ra_s: 20.0,
            dmod_m: 150.0,
            zthr_m: 100.0,
        }
    }
}

/// Validates that all scalar inputs are finite.
pub fn inputs_are_finite(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite())
}

/// Computes modified horizontal tau in seconds for a closing intruder.
pub fn modified_tau_s(range_m: f64, range_rate_mps: f64, dmod_m: f64) -> f64 {
    if range_rate_mps >= -1e-6 {
        return f64::INFINITY;
    }
    (range_m - dmod_m).max(0.0) / (-range_rate_mps)
}

/// Solves for the vertical TCAS resolution advisory given ownship and intruder states.
pub fn solve_tcas_advisory(
    range_m: f64,
    range_rate_mps: f64,
    own_alt_m: f64,
    own_vz_mps: f64,
    intruder_alt_m: f64,
    intruder_vz_mps: f64,
    config: &TcasConfig,
) -> TcasAdvisory {
    if !inputs_are_finite(&[
        range_m,
        range_rate_mps,
        own_alt_m,
        own_vz_mps,
        intruder_alt_m,
        intruder_vz_mps,
    ]) || range_m < 0.0
    {
        return TcasAdvisory::Clear;
    }
    let tau = modified_tau_s(range_m, range_rate_mps, config.dmod_m);
    if tau > config.tau_ta_s && range_m > config.dmod_m {
        return TcasAdvisory::Clear;
    }
    if tau > config.tau_ra_s && range_m > config.dmod_m {
        return TcasAdvisory::TrafficAdvisory;
    }
    let dz = own_alt_m - intruder_alt_m;
    let proj_dz = dz + (own_vz_mps - intruder_vz_mps) * tau.min(config.tau_ra_s);
    if dz.abs() >= config.zthr_m && proj_dz.abs() >= config.zthr_m && dz * proj_dz > 0.0 {
        return TcasAdvisory::LevelOff;
    }
    if proj_dz >= 0.0 {
        TcasAdvisory::Climb
    } else {
        TcasAdvisory::Descend
    }
}
