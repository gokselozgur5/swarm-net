//! RF jammer localization from distributed RSSI/SNR sensor observations.

use crate::vec3::Vec3;

/// Errors returned by jammer localization routines.
#[derive(Debug, Clone, PartialEq)]
pub enum JammerLocError {
    /// Fewer than three valid observations were provided.
    InsufficientObservations,
    /// Path-loss exponent or reference parameters are invalid.
    InvalidModelParams,
    /// Observations are geometrically degenerate or weights sum to zero.
    DegenerateGeometry,
}

/// A single sensor observation of a suspected jammer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorObservation {
    pub sensor_pos: Vec3,
    pub rssi_dbm: f64,
    pub snr_db: f64,
}

/// Estimated 3D position and uncertainty of the jammer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JammerEstimate {
    pub position: Vec3,
    pub uncertainty_m: f64,
    pub confidence: f64,
}

/// Estimate distance in meters from RSSI using a log-distance path-loss model.
pub fn estimate_distance_m(
    rssi_dbm: f64,
    tx_power_1m_dbm: f64,
    path_loss_exp: f64,
) -> Result<f64, JammerLocError> {
    if !rssi_dbm.is_finite()
        || !tx_power_1m_dbm.is_finite()
        || !path_loss_exp.is_finite()
        || path_loss_exp <= 0.0
    {
        return Err(JammerLocError::InvalidModelParams);
    }
    let exp = (tx_power_1m_dbm - rssi_dbm) / (10.0 * path_loss_exp);
    Ok(10.0_f64.powf(exp).max(0.1))
}

/// Localize a jammer using inverse-distance weighted centroid with SNR gating.
pub fn localize_jammer(
    observations: &[SensorObservation],
    tx_power_1m_dbm: f64,
    path_loss_exp: f64,
) -> Result<JammerEstimate, JammerLocError> {
    if observations.len() < 3 {
        return Err(JammerLocError::InsufficientObservations);
    }
    let mut sum_w = 0.0;
    let mut acc = Vec3::zero();
    let mut min_dist = f64::INFINITY;
    for obs in observations {
        let d = estimate_distance_m(obs.rssi_dbm, tx_power_1m_dbm, path_loss_exp)?;
        let snr_factor = (obs.snr_db.max(0.0) + 1.0).min(30.0);
        let w = snr_factor / (d * d);
        sum_w += w;
        acc = acc + obs.sensor_pos * w;
        if d < min_dist {
            min_dist = d;
        }
    }
    if sum_w <= 0.0 || !sum_w.is_finite() {
        return Err(JammerLocError::DegenerateGeometry);
    }
    let position = acc * (1.0 / sum_w);
    let confidence = (observations.len() as f64 / 6.0).clamp(0.1, 1.0);
    Ok(JammerEstimate { position, uncertainty_m: min_dist * 0.25, confidence })
}
