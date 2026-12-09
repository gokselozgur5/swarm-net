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
            self.jump_margin_m,
            self.jump_penalty_scale,
            self.idle_grace_s,
            self.idle_decay_rate_per_s,
        ];
        let unit = [
            self.signature_penalty,
            self.max_step_penalty,
            self.recovery_rate,
            self.quarantine_threshold,
            self.suspect_threshold,
            self.rehab_threshold,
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
    let valid_pos =
        obs.position.x.is_finite() && obs.position.y.is_finite() && obs.position.z.is_finite();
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
    let timestamp_regression = matches!(prev_ts_s, Some(t) if obs.timestamp_s <= t);
    let (jump_distance_m, max_allowed_m, jump_ratio) = match (prev_pos, prev_ts_s) {
        (Some(prev), Some(prev_t)) => {
            let dt = (obs.timestamp_s - prev_t).max(0.0);
            let allowed = cfg.jump_margin_m + cfg.max_speed_mps * dt;
            let dist = obs.position.sub(prev).norm();
            let excess = (dist - allowed).max(0.0);
            let ratio = if allowed > 1e-9 {
                excess / allowed
            } else {
                excess
            };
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

/// Applies exponential trust decay when a node remains silent beyond the grace window.
pub fn apply_idle_trust_decay(
    trust: f64,
    dt_s: f64,
    cfg: &QuarantineConfig,
) -> Result<f64, QuarantineError> {
    cfg.validate()?;
    if !trust.is_finite() || !(0.0..=1.0).contains(&trust) || !dt_s.is_finite() || dt_s < 0.0 {
        return Err(QuarantineError::InvalidInput);
    }
    if dt_s <= cfg.idle_grace_s {
        return Ok(trust);
    }
    let decayed = trust * (-cfg.idle_decay_rate_per_s * (dt_s - cfg.idle_grace_s)).exp();
    Ok(decayed.clamp(0.0, 1.0))
}

/// Updates trust score by penalizing anomalies or recovering toward 1.0 on clean frames.
pub fn update_trust_score(
    trust: f64,
    anomaly_score: f64,
    cfg: &QuarantineConfig,
) -> Result<f64, QuarantineError> {
    cfg.validate()?;
    if !trust.is_finite()
        || !(0.0..=1.0).contains(&trust)
        || !anomaly_score.is_finite()
        || anomaly_score < 0.0
    {
        return Err(QuarantineError::InvalidInput);
    }
    let next = if anomaly_score > 0.0 {
        trust - anomaly_score
    } else {
        trust + cfg.recovery_rate * (1.0 - trust)
    };
    Ok(next.clamp(0.0, 1.0))
}

/// Evaluates quarantine latch and rehabilitation hysteresis transition.
pub fn evaluate_quarantine_transition(
    prev_state: NodeTrustState,
    trust: f64,
    clean_streak: u32,
    cfg: &QuarantineConfig,
) -> Result<(NodeTrustState, bool), QuarantineError> {
    cfg.validate()?;
    if !trust.is_finite() || !(0.0..=1.0).contains(&trust) {
        return Err(QuarantineError::InvalidInput);
    }
    if trust <= cfg.quarantine_threshold {
        return Ok((
            NodeTrustState::Quarantined,
            prev_state != NodeTrustState::Quarantined,
        ));
    }
    if prev_state == NodeTrustState::Quarantined {
        let rehab_ready = trust >= cfg.rehab_threshold && clean_streak >= cfg.rehab_clean_streak;
        return Ok((
            if rehab_ready {
                NodeTrustState::Trusted
            } else {
                NodeTrustState::Quarantined
            },
            false,
        ));
    }
    let next = if trust < cfg.suspect_threshold {
        NodeTrustState::Suspect
    } else {
        NodeTrustState::Trusted
    };
    Ok((next, false))
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct NodeRecord {
    trust: f64,
    state: NodeTrustState,
    clean_streak: u32,
    quarantine_count: u32,
    last_position: Option<Vec3>,
    last_position_s: Option<f64>,
    last_seen_s: f64,
    last_eval_s: f64,
}

impl NodeRecord {
    fn advance_idle_to(
        &mut self,
        now_s: f64,
        cfg: &QuarantineConfig,
    ) -> Result<(), QuarantineError> {
        let grace_end = self.last_seen_s + cfg.idle_grace_s;
        let start = self.last_eval_s.max(grace_end);
        if now_s > start {
            self.trust =
                (self.trust * (-cfg.idle_decay_rate_per_s * (now_s - start)).exp()).clamp(0.0, 1.0);
        }
        self.last_eval_s = self.last_eval_s.max(now_s);
        let (state, newly_q) =
            evaluate_quarantine_transition(self.state, self.trust, self.clean_streak, cfg)?;
        self.state = state;
        if newly_q {
            self.quarantine_count += 1;
            self.clean_streak = 0;
        }
        Ok(())
    }

    fn to_snapshot(&self, node_id: u32) -> NodeTrustSnapshot {
        NodeTrustSnapshot {
            node_id,
            trust: self.trust,
            state: self.state,
            clean_streak: self.clean_streak,
            quarantine_count: self.quarantine_count,
            last_seen_s: self.last_seen_s,
        }
    }
}

/// Stateful per-node Byzantine anomaly monitor, trust decay tracker, and quarantine registry.
#[derive(Debug, Clone)]
pub struct SwarmQuarantineRegistry {
    config: QuarantineConfig,
    nodes: BTreeMap<u32, NodeRecord>,
}

impl SwarmQuarantineRegistry {
    /// Creates a registry with default quarantine thresholds.
    pub fn new() -> Self {
        Self {
            config: QuarantineConfig::default(),
            nodes: BTreeMap::new(),
        }
    }

    /// Creates a registry after validating the supplied configuration.
    pub fn with_config(config: QuarantineConfig) -> Result<Self, QuarantineError> {
        config.validate()?;
        Ok(Self {
            config,
            nodes: BTreeMap::new(),
        })
    }
}

impl Default for SwarmQuarantineRegistry {
    fn default() -> Self {
        Self::new()
    }
}

impl SwarmQuarantineRegistry {
    /// Returns the trust snapshot for `node_id` if registered.
    pub fn snapshot(&self, node_id: u32) -> Option<NodeTrustSnapshot> {
        self.nodes.get(&node_id).map(|rec| rec.to_snapshot(node_id))
    }

    /// Returns true if `node_id` is currently latched in quarantine.
    pub fn is_quarantined(&self, node_id: u32) -> bool {
        matches!(self.nodes.get(&node_id), Some(r) if r.state == NodeTrustState::Quarantined)
    }

    /// Lists node IDs that are currently trusted or suspect.
    pub fn active_nodes(&self) -> Vec<u32> {
        self.nodes
            .iter()
            .filter(|(_, r)| r.state != NodeTrustState::Quarantined)
            .map(|(id, _)| *id)
            .collect()
    }

    /// Lists node IDs that are currently quarantined.
    pub fn quarantined_nodes(&self) -> Vec<u32> {
        self.nodes
            .iter()
            .filter(|(_, r)| r.state == NodeTrustState::Quarantined)
            .map(|(id, _)| *id)
            .collect()
    }

    /// Manually latches a known node into quarantine and clears its clean streak.
    pub fn force_quarantine(&mut self, node_id: u32) -> Result<NodeTrustSnapshot, QuarantineError> {
        let rec = self
            .nodes
            .get_mut(&node_id)
            .ok_or(QuarantineError::UnknownNode)?;
        if rec.state != NodeTrustState::Quarantined {
            rec.quarantine_count += 1;
        }
        rec.state = NodeTrustState::Quarantined;
        rec.trust = rec.trust.min(self.config.quarantine_threshold);
        rec.clean_streak = 0;
        Ok(rec.to_snapshot(node_id))
    }
}

impl SwarmQuarantineRegistry {
    /// Ingests an observation, updates trust and quarantine state, and guards against spoof poisoning.
    pub fn ingest(&mut self, obs: NodeObservation) -> Result<NodeTrustSnapshot, QuarantineError> {
        validate_observation(&obs)?;
        let (
            prev_pos,
            prev_pos_s,
            prev_ts,
            base_trust,
            prev_state,
            prev_streak,
            q_count,
            prev_eval,
        ) = match self.nodes.get(&obs.node_id).copied() {
            Some(mut r) => {
                if obs.signature_valid {
                    r.advance_idle_to(obs.timestamp_s, &self.config)?;
                }
                (
                    r.last_position,
                    r.last_position_s,
                    Some(r.last_seen_s),
                    r.trust,
                    r.state,
                    r.clean_streak,
                    r.quarantine_count,
                    r.last_eval_s,
                )
            }
            None => (
                None,
                None,
                None,
                1.0,
                NodeTrustState::Trusted,
                0,
                0,
                if obs.signature_valid {
                    obs.timestamp_s
                } else {
                    0.0
                },
            ),
        };
        let mut report = score_observation_anomaly(prev_pos, prev_pos_s, &obs, &self.config)?;
        if !report.timestamp_regression && matches!(prev_ts, Some(t) if obs.timestamp_s <= t) {
            report.timestamp_regression = true;
            report.anomaly_score = (report.anomaly_score + self.config.signature_penalty)
                .min(self.config.max_step_penalty);
        }
        let clean = report.anomaly_score == 0.0;
        let trust = update_trust_score(base_trust, report.anomaly_score, &self.config)?;
        let clean_streak = if clean {
            prev_streak.saturating_add(1)
        } else {
            0
        };
        let (state, newly_q) =
            evaluate_quarantine_transition(prev_state, trust, clean_streak, &self.config)?;
        let (next_pos, next_pos_s) = if clean {
            (Some(obs.position), Some(obs.timestamp_s))
        } else {
            (prev_pos, prev_pos_s)
        };
        let next_ts = if !report.timestamp_regression && obs.signature_valid {
            obs.timestamp_s
        } else {
            prev_ts.unwrap_or(0.0)
        };
        let next_eval = if obs.signature_valid {
            prev_eval.max(obs.timestamp_s)
        } else {
            prev_eval
        };
        let rec = NodeRecord {
            trust,
            state,
            clean_streak,
            quarantine_count: q_count + u32::from(newly_q),
            last_position: next_pos,
            last_position_s: next_pos_s,
            last_seen_s: next_ts,
            last_eval_s: next_eval,
        };
        self.nodes.insert(obs.node_id, rec);
        Ok(rec.to_snapshot(obs.node_id))
    }
}

impl SwarmQuarantineRegistry {
    /// Applies idle trust decay across all tracked nodes up to timestamp `now_s`.
    pub fn decay_idle(&mut self, now_s: f64) -> Result<Vec<NodeTrustSnapshot>, QuarantineError> {
        if !now_s.is_finite() || now_s < 0.0 {
            return Err(QuarantineError::InvalidInput);
        }
        let mut snapshots = Vec::with_capacity(self.nodes.len());
        for (&node_id, rec) in &mut self.nodes {
            rec.advance_idle_to(now_s, &self.config)?;
            snapshots.push(rec.to_snapshot(node_id));
        }
        Ok(snapshots)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn obs(node_id: u32, timestamp_s: f64, x: f64, signature_valid: bool) -> NodeObservation {
        NodeObservation {
            node_id,
            timestamp_s,
            position: Vec3::new(x, 0.0, 0.0),
            signature_valid,
        }
    }

    #[test]
    fn config_and_input_validation_reject_bad_bounds() {
        let mut cfg = QuarantineConfig::default();
        assert_eq!(cfg.validate(), Ok(()));
        cfg.max_speed_mps = 0.0;
        assert_eq!(cfg.validate(), Err(QuarantineError::InvalidConfig));
        cfg = QuarantineConfig {
            quarantine_threshold: 0.8,
            suspect_threshold: 0.7,
            ..Default::default()
        };
        assert_eq!(cfg.validate(), Err(QuarantineError::InvalidConfig));
        assert_eq!(
            validate_observation(&obs(1, -0.1, 0.0, true)),
            Err(QuarantineError::InvalidInput)
        );
        assert_eq!(
            validate_observation(&obs(1, 1.0, f64::NAN, true)),
            Err(QuarantineError::InvalidInput)
        );
    }

    #[test]
    fn anomaly_scoring_flags_spoof_jumps_signatures_and_replays() {
        let cfg = QuarantineConfig::default();
        let clean = score_observation_anomaly(
            Some(Vec3::new(0.0, 0.0, 0.0)),
            Some(0.0),
            &obs(1, 1.0, 20.0, true),
            &cfg,
        )
        .unwrap();
        assert_eq!(clean.anomaly_score, 0.0);
        let jump = score_observation_anomaly(
            Some(Vec3::new(0.0, 0.0, 0.0)),
            Some(1.0),
            &obs(1, 2.0, 120.0, true),
            &cfg,
        )
        .unwrap();
        assert!(jump.jump_ratio > 1.0 && jump.anomaly_score > 0.0);
        let bad_sig = score_observation_anomaly(
            Some(Vec3::new(0.0, 0.0, 0.0)),
            Some(1.0),
            &obs(1, 2.0, 5.0, false),
            &cfg,
        )
        .unwrap();
        assert!((bad_sig.anomaly_score - cfg.signature_penalty).abs() < 1e-9);
        let replay = score_observation_anomaly(
            Some(Vec3::new(0.0, 0.0, 0.0)),
            Some(5.0),
            &obs(1, 4.0, 5.0, true),
            &cfg,
        )
        .unwrap();
        assert!(replay.timestamp_regression && replay.anomaly_score >= cfg.signature_penalty);
    }

    #[test]
    fn quarantine_latch_blocks_spoof_poisoning_and_requires_hysteresis() {
        let mut reg = SwarmQuarantineRegistry::new();
        assert_eq!(
            reg.ingest(obs(7, 0.0, 0.0, true)).unwrap().state,
            NodeTrustState::Trusted
        );
        assert_eq!(
            reg.ingest(obs(7, 1.0, 5.0, false)).unwrap().state,
            NodeTrustState::Suspect
        );
        let q = reg.ingest(obs(7, 2.0, 200.0, true)).unwrap();
        assert_eq!(
            (q.state, q.quarantine_count),
            (NodeTrustState::Quarantined, 1)
        );
        for step in 3..=7 {
            let s = reg
                .ingest(obs(7, step as f64, (step * 2) as f64, true))
                .unwrap();
            assert_eq!(s.state, NodeTrustState::Quarantined);
        }
        let rehab = reg.ingest(obs(7, 8.0, 16.0, true)).unwrap();
        assert_eq!(rehab.state, NodeTrustState::Trusted);
        assert!(rehab.trust >= 0.75 && reg.active_nodes() == vec![7]);
    }

    #[test]
    fn idle_decay_is_idempotent_and_force_quarantine_latches() {
        let mut reg_a = SwarmQuarantineRegistry::new();
        let mut reg_b = SwarmQuarantineRegistry::new();
        reg_a.ingest(obs(1, 0.0, 0.0, true)).unwrap();
        reg_b.ingest(obs(1, 0.0, 0.0, true)).unwrap();
        let snap_a = reg_a.decay_idle(15.0).unwrap()[0];
        reg_b.decay_idle(10.0).unwrap();
        let snap_b = reg_b.decay_idle(15.0).unwrap()[0];
        assert!((snap_a.trust - snap_b.trust).abs() < 1e-12);
        reg_a.decay_idle(60.0).unwrap();
        assert!(reg_a.is_quarantined(1) && reg_a.quarantined_nodes() == vec![1]);
        assert_eq!(
            reg_a.force_quarantine(99),
            Err(QuarantineError::UnknownNode)
        );
        reg_a.ingest(obs(2, 0.0, 0.0, true)).unwrap();
        assert_eq!(
            reg_a.force_quarantine(2).unwrap().state,
            NodeTrustState::Quarantined
        );
    }

    #[test]
    fn single_jump_glitch_does_not_lock_out_fast_honest_node() {
        let mut reg = SwarmQuarantineRegistry::new();
        for t in 0..=2 {
            let snap = reg.ingest(obs(1, t as f64, (t * 25) as f64, true)).unwrap();
            assert_eq!(snap.state, NodeTrustState::Trusted);
        }
        let glitch = reg.ingest(obs(1, 3.0, 1000.0, true)).unwrap();
        assert_eq!(glitch.state, NodeTrustState::Quarantined);

        let after = reg.ingest(obs(1, 4.0, 100.0, true)).unwrap();
        assert_eq!(after.clean_streak, 1);

        let mut final_snap = after;
        for t in 5..=20 {
            final_snap = reg.ingest(obs(1, t as f64, (t * 25) as f64, true)).unwrap();
        }
        assert_eq!(final_snap.state, NodeTrustState::Trusted);
        assert!(final_snap.trust >= 0.75);
    }

    #[test]
    fn unsigned_far_future_frame_does_not_decay_or_poison_timestamps() {
        let mut reg = SwarmQuarantineRegistry::new();
        for t in 0..=2 {
            reg.ingest(obs(5, t as f64, t as f64, true)).unwrap();
        }
        let spoof = reg.ingest(obs(5, 1e6, 2.0, false)).unwrap();
        assert_eq!(spoof.state, NodeTrustState::Suspect);
        assert!((spoof.trust - 0.55).abs() < 1e-9);
        assert_eq!(spoof.last_seen_s, 2.0);

        for t in 3..=11 {
            reg.ingest(obs(5, t as f64, t as f64, true)).unwrap();
        }
        reg.decay_idle(611.0).unwrap();
        assert!(reg.is_quarantined(5));

        let first_spoof = reg.ingest(obs(9, 1e6, 0.0, false)).unwrap();
        assert_eq!(first_spoof.last_seen_s, 0.0);
        let mut recovered = first_spoof;
        for t in 0..30 {
            recovered = reg.ingest(obs(9, t as f64, t as f64, true)).unwrap();
        }
        assert_eq!(recovered.state, NodeTrustState::Trusted);
        assert!(recovered.trust >= 0.99);
    }

    #[test]
    fn equal_timestamp_duplicates_do_not_rehabilitate_or_keep_silent_node_trusted() {
        let cfg = QuarantineConfig::default();
        let dup = score_observation_anomaly(
            Some(Vec3::new(0.0, 0.0, 0.0)),
            Some(5.0),
            &obs(1, 5.0, 0.0, true),
            &cfg,
        )
        .unwrap();
        assert!(dup.timestamp_regression && dup.anomaly_score >= cfg.signature_penalty);

        let mut reg = SwarmQuarantineRegistry::new();
        reg.ingest(obs(7, 0.0, 0.0, true)).unwrap();
        assert_eq!(
            reg.ingest(obs(7, 1.0, 500.0, true)).unwrap().state,
            NodeTrustState::Quarantined
        );
        let mut last = reg.ingest(obs(7, 2.0, 10.0, true)).unwrap();
        for _ in 0..7 {
            last = reg.ingest(obs(7, 2.0, 10.0, true)).unwrap();
        }
        assert_eq!(last.state, NodeTrustState::Quarantined);
        assert_eq!(last.clean_streak, 0);

        let mut silent = SwarmQuarantineRegistry::new();
        for t in 0..=10 {
            silent.ingest(obs(8, t as f64, t as f64, true)).unwrap();
        }
        silent.decay_idle(60.0).unwrap();
        assert!(silent.is_quarantined(8));
        for sec in 61..=68 {
            silent.decay_idle(sec as f64).unwrap();
            let s = silent.ingest(obs(8, 10.0, 10.0, true)).unwrap();
            assert_eq!(s.state, NodeTrustState::Quarantined);
        }
    }
}
