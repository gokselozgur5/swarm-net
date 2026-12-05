//! Byzantine and spoofed node quarantine with trust decay and hysteresis rehabilitation.

use std::collections::BTreeMap;

use crate::vec3::Vec3;

/// Errors returned by swarm quarantine evaluation and state tracking.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuarantineError {
    InvalidConfig,
    InvalidInput,
    UnknownNode,
}

/// Trust classification of a tracked swarm node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NodeTrustState {
    Trusted,
    Suspect,
    Quarantined,
}

/// Thresholds and decay parameters governing anomaly scoring and quarantine latch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuarantineConfig {
    pub max_speed_mps: f64,
    pub jump_margin_m: f64,
    pub signature_penalty: f64,
    pub jump_penalty_scale: f64,
    pub max_step_penalty: f64,
    pub idle_grace_s: f64,
    pub idle_decay_rate_per_s: f64,
    pub recovery_rate: f64,
    pub suspect_threshold: f64,
    pub quarantine_threshold: f64,
    pub rehab_threshold: f64,
    pub rehab_clean_streak: u32,
}

impl Default for QuarantineConfig {
    fn default() -> Self {
        Self {
            max_speed_mps: 35.0,
            jump_margin_m: 4.0,
            signature_penalty: 0.45,
            jump_penalty_scale: 0.25,
            max_step_penalty: 0.90,
            idle_grace_s: 5.0,
            idle_decay_rate_per_s: 0.05,
            recovery_rate: 0.20,
            suspect_threshold: 0.70,
            quarantine_threshold: 0.35,
            rehab_threshold: 0.75,
            rehab_clean_streak: 5,
        }
    }
}

impl QuarantineConfig {
    /// Validates physical kinematic limits, penalty bounds, and hysteresis ordering.
    pub fn validate(&self) -> Result<(), QuarantineError> {
        let non_neg = [
            self.jump_margin_m, self.jump_penalty_scale,
            self.idle_grace_s, self.idle_decay_rate_per_s,
        ];
        let unit = [
            self.signature_penalty, self.max_step_penalty, self.recovery_rate,
            self.quarantine_threshold, self.suspect_threshold, self.rehab_threshold,
        ];
        if !self.max_speed_mps.is_finite()
            || self.max_speed_mps <= 0.0
            || non_neg.iter().any(|v| !v.is_finite() || *v < 0.0)
            || unit.iter().any(|v| !v.is_finite() || *v < 0.0 || *v > 1.0)
            || self.quarantine_threshold >= self.suspect_threshold
            || self.quarantine_threshold >= self.rehab_threshold
            || self.rehab_clean_streak == 0
        {
            return Err(QuarantineError::InvalidConfig);
        }
        Ok(())
    }
}

/// Signed telemetry observation ingested for a single swarm node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NodeObservation {
    pub node_id: u32,
    pub timestamp_s: f64,
    pub position: Vec3,
    pub signature_valid: bool,
}

/// Kinematic and authentication anomaly breakdown for one observation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnomalyReport {
    pub jump_distance_m: f64,
    pub max_allowed_m: f64,
    pub jump_ratio: f64,
    pub signature_valid: bool,
    pub timestamp_regression: bool,
    pub anomaly_score: f64,
}

/// Current trust and quarantine status snapshot for a tracked node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NodeTrustSnapshot {
    pub node_id: u32,
    pub trust: f64,
    pub state: NodeTrustState,
    pub clean_streak: u32,
    pub quarantine_count: u32,
    pub last_seen_s: f64,
}

/// Validates finite timestamps and coordinates on an incoming node observation.
pub fn validate_observation(obs: &NodeObservation) -> Result<(), QuarantineError> {
    let valid_pos = obs.position.x.is_finite() && obs.position.y.is_finite() && obs.position.z.is_finite();
    if !obs.timestamp_s.is_finite() || obs.timestamp_s < 0.0 || !valid_pos {
        return Err(QuarantineError::InvalidInput);
    }
    Ok(())
}

/// Scores kinematic position jumps, timestamp regressions, and signature failures.
pub fn score_observation_anomaly(
    prev_pos: Option<Vec3>,
    prev_ts_s: Option<f64>,
    obs: &NodeObservation,
    cfg: &QuarantineConfig,
) -> Result<AnomalyReport, QuarantineError> {
    cfg.validate()?;
    validate_observation(obs)?;
    let timestamp_regression = matches!(prev_ts_s, Some(t) if obs.timestamp_s < t);
    let (jump_distance_m, max_allowed_m, jump_ratio) = match (prev_pos, prev_ts_s) {
        (Some(prev), Some(prev_t)) => {
            let dt = (obs.timestamp_s - prev_t).max(0.0);
            let allowed = cfg.jump_margin_m + cfg.max_speed_mps * dt;
            let dist = obs.position.sub(prev).norm();
            let excess = (dist - allowed).max(0.0);
            let ratio = if allowed > 1e-9 { excess / allowed } else { excess };
            (dist, allowed, ratio)
        }
        _ => (0.0, cfg.jump_margin_m, 0.0),
    };
    let mut score = cfg.jump_penalty_scale * jump_ratio;
    if !obs.signature_valid {
        score += cfg.signature_penalty;
    }
    if timestamp_regression {
        score += cfg.signature_penalty;
    }
    Ok(AnomalyReport {
        jump_distance_m,
        max_allowed_m,
        jump_ratio,
        signature_valid: obs.signature_valid,
        timestamp_regression,
        anomaly_score: score.clamp(0.0, cfg.max_step_penalty),
    })
}
