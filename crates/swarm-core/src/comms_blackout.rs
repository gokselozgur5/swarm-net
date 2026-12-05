//! RF communications blackout dead-reckoning and rally point fallback.

use crate::vec3::Vec3;

/// Errors returned by blackout tracking and rally fallback selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlackoutError {
    InvalidConfig,
    InvalidInput,
    NoSafeRallyPoint,
}

/// Current communications phase derived from elapsed blackout duration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlackoutPhase {
    Nominal,
    Degraded,
    Blackout,
}

/// Configuration for blackout thresholds, drift growth, and rally safety margins.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BlackoutConfig {
    pub degraded_timeout_s: f64,
    pub blackout_timeout_s: f64,
    pub base_uncertainty_m: f64,
    pub drift_rate_mps: f64,
    pub max_drift_radius_m: f64,
    pub min_rally_clearance_m: f64,
}

impl Default for BlackoutConfig {
    fn default() -> Self {
        Self {
            degraded_timeout_s: 3.0,
            blackout_timeout_s: 10.0,
            base_uncertainty_m: 1.5,
            drift_rate_mps: 0.8,
            max_drift_radius_m: 250.0,
            min_rally_clearance_m: 5.0,
        }
    }
}

impl BlackoutConfig {
    /// Validates threshold ordering and non-negative finite drift bounds.
    pub fn validate(&self) -> Result<(), BlackoutError> {
        let non_neg = [
            self.base_uncertainty_m,
            self.drift_rate_mps,
            self.min_rally_clearance_m,
        ];
        if !self.degraded_timeout_s.is_finite()
            || self.degraded_timeout_s <= 0.0
            || !self.blackout_timeout_s.is_finite()
            || self.blackout_timeout_s < self.degraded_timeout_s
            || non_neg.iter().any(|v| !v.is_finite() || *v < 0.0)
            || !self.max_drift_radius_m.is_finite()
            || self.max_drift_radius_m < self.base_uncertainty_m
        {
            return Err(BlackoutError::InvalidConfig);
        }
        Ok(())
    }
}

/// Candidate safe rally point for comms-blackout fallback.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RallyPoint {
    pub id: u32,
    pub position: Vec3,
    pub safe_radius_m: f64,
}

/// Selected rally point and clearance metrics relative to drift uncertainty.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RallySelection {
    pub rally_id: u32,
    pub position: Vec3,
    pub distance_m: f64,
    pub clearance_margin_m: f64,
}

fn is_finite_vec3(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// Propagates dead-reckoned position forward over `dt_s` seconds.
pub fn propagate_dead_reckoning(origin: Vec3, velocity_mps: Vec3, dt_s: f64) -> Result<Vec3, BlackoutError> {
    if !is_finite_vec3(origin) || !is_finite_vec3(velocity_mps) || !dt_s.is_finite() || dt_s < 0.0 {
        return Err(BlackoutError::InvalidInput);
    }
    Ok(origin.add(velocity_mps.scale(dt_s)))
}

/// Computes bounded position drift radius (m) after `elapsed_s` without RF link.
pub fn compute_drift_radius(elapsed_s: f64, cfg: &BlackoutConfig) -> Result<f64, BlackoutError> {
    cfg.validate()?;
    if !elapsed_s.is_finite() || elapsed_s < 0.0 {
        return Err(BlackoutError::InvalidInput);
    }
    Ok((cfg.base_uncertainty_m + cfg.drift_rate_mps * elapsed_s).min(cfg.max_drift_radius_m))
}

/// Classifies the current RF link phase from elapsed silence duration.
pub fn classify_blackout_phase(elapsed_s: f64, cfg: &BlackoutConfig) -> Result<BlackoutPhase, BlackoutError> {
    cfg.validate()?;
    if !elapsed_s.is_finite() || elapsed_s < 0.0 {
        return Err(BlackoutError::InvalidInput);
    }
    if elapsed_s >= cfg.blackout_timeout_s {
        Ok(BlackoutPhase::Blackout)
    } else if elapsed_s >= cfg.degraded_timeout_s {
        Ok(BlackoutPhase::Degraded)
    } else {
        Ok(BlackoutPhase::Nominal)
    }
}
