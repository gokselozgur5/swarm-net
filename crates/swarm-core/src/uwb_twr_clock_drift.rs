//! Double-sided two-way ranging (DS-TWR) UWB clock-drift compensated estimator.

/// Speed of light in vacuum (meters per second).
pub const SPEED_OF_LIGHT_MPS: f64 = 299_792_458.0;

/// Configuration for DS-TWR UWB ranging.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UwbTwrConfig {
    /// Signal propagation speed in meters per second.
    pub speed_of_light_mps: f64,
}

impl Default for UwbTwrConfig {
    fn default() -> Self {
        Self {
            speed_of_light_mps: SPEED_OF_LIGHT_MPS,
        }
    }
}

/// Four-timestamp DS-TWR delay measurements in seconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DsTwrDelays {
    pub t_round1_s: f64,
    pub t_reply1_s: f64,
    pub t_round2_s: f64,
    pub t_reply2_s: f64,
}

/// Validates that all DS-TWR delays are finite and non-negative, and denominator > 0.
pub fn is_valid_delays(delays: &DsTwrDelays) -> bool {
    let vals = [
        delays.t_round1_s,
        delays.t_reply1_s,
        delays.t_round2_s,
        delays.t_reply2_s,
    ];
    if vals.iter().any(|v| !v.is_finite() || *v < 0.0) {
        return false;
    }
    vals.iter().sum::<f64>() > 0.0
}

/// Computes clock-drift compensated time-of-flight in seconds using Alt-DS-TWR.
pub fn estimate_tof_s(delays: &DsTwrDelays) -> Option<f64> {
    if !is_valid_delays(delays) {
        return None;
    }
    let num = delays.t_round1_s * delays.t_round2_s - delays.t_reply1_s * delays.t_reply2_s;
    let den = delays.t_round1_s + delays.t_round2_s + delays.t_reply1_s + delays.t_reply2_s;
    let tof = num / den;
    if tof.is_finite() && tof >= 0.0 {
        Some(tof)
    } else {
        None
    }
}

/// Estimates range distance in meters from DS-TWR delays and configuration.
pub fn estimate_distance_m(delays: &DsTwrDelays, config: &UwbTwrConfig) -> Option<f64> {
    if !config.speed_of_light_mps.is_finite() || config.speed_of_light_mps <= 0.0 {
        return None;
    }
    estimate_tof_s(delays).map(|tof| tof * config.speed_of_light_mps)
}
