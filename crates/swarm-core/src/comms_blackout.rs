//! RF communications blackout dead-reckoning and rally point fallback.

use crate::jamming::JamZone;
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
pub fn propagate_dead_reckoning(
    origin: Vec3,
    velocity_mps: Vec3,
    dt_s: f64,
) -> Result<Vec3, BlackoutError> {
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
pub fn classify_blackout_phase(
    elapsed_s: f64,
    cfg: &BlackoutConfig,
) -> Result<BlackoutPhase, BlackoutError> {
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

fn validate_jam_zones(jam_zones: &[JamZone]) -> Result<(), BlackoutError> {
    for zone in jam_zones {
        if zone.loss_prob.is_nan() {
            return Err(BlackoutError::InvalidInput);
        }
        if zone.loss_prob > 0.0
            && (!is_finite_vec3(zone.center)
                || zone.radius.is_nan()
                || zone.radius == f64::NEG_INFINITY)
        {
            return Err(BlackoutError::InvalidInput);
        }
    }
    Ok(())
}

fn rally_clearance_margin(
    rally: &RallyPoint,
    drift_radius_m: f64,
    jam_zones: &[JamZone],
    min_clearance: f64,
) -> Option<f64> {
    if !is_finite_vec3(rally.position)
        || !rally.safe_radius_m.is_finite()
        || rally.safe_radius_m < min_clearance
    {
        return None;
    }
    let mut min_margin = rally.safe_radius_m;
    for zone in jam_zones.iter().filter(|z| z.loss_prob > 0.0) {
        if zone.radius.is_infinite() {
            return None;
        }
        let edge_dist = rally.position.sub(zone.center).norm() - zone.radius.max(0.0);
        min_margin = min_margin.min(edge_dist - drift_radius_m);
    }
    (min_margin >= min_clearance).then_some(min_margin)
}

/// Selects the nearest safe rally point outside active jamming and drift margins.
pub fn select_nearest_safe_rally(
    estimated_pos: Vec3,
    drift_radius_m: f64,
    rallies: &[RallyPoint],
    jam_zones: &[JamZone],
    cfg: &BlackoutConfig,
) -> Result<RallySelection, BlackoutError> {
    cfg.validate()?;
    if !is_finite_vec3(estimated_pos) || !drift_radius_m.is_finite() || drift_radius_m < 0.0 {
        return Err(BlackoutError::InvalidInput);
    }
    validate_jam_zones(jam_zones)?;
    let mut best: Option<RallySelection> = None;
    for rally in rallies {
        let Some(margin) =
            rally_clearance_margin(rally, drift_radius_m, jam_zones, cfg.min_rally_clearance_m)
        else {
            continue;
        };
        let dist = estimated_pos.sub(rally.position).norm();
        let cand = RallySelection {
            rally_id: rally.id,
            position: rally.position,
            distance_m: dist,
            clearance_margin_m: margin,
        };
        let better = best.map_or(true, |b| {
            dist < b.distance_m - 1e-9
                || ((dist - b.distance_m).abs() <= 1e-9
                    && (margin > b.clearance_margin_m + 1e-9
                        || ((margin - b.clearance_margin_m).abs() <= 1e-9
                            && rally.id < b.rally_id)))
        });
        if better {
            best = Some(cand);
        }
    }
    best.ok_or(BlackoutError::NoSafeRallyPoint)
}

/// Snapshot of dead-reckoned position, uncertainty, and blackout phase.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BlackoutSnapshot {
    pub phase: BlackoutPhase,
    pub elapsed_blackout_s: f64,
    pub estimated_position: Vec3,
    pub drift_radius_m: f64,
}

/// Stateful RF blackout tracker combining dead-reckoning and drift tracking.
#[derive(Debug, Clone, PartialEq)]
pub struct BlackoutTracker {
    config: BlackoutConfig,
    elapsed_blackout_s: f64,
    estimated_position: Vec3,
    last_velocity_mps: Vec3,
}

impl BlackoutTracker {
    /// Creates a new tracker initialized at `initial_pos` with nominal link state.
    pub fn new(config: BlackoutConfig, initial_pos: Vec3) -> Result<Self, BlackoutError> {
        config.validate()?;
        if !is_finite_vec3(initial_pos) {
            return Err(BlackoutError::InvalidInput);
        }
        Ok(Self {
            config,
            elapsed_blackout_s: 0.0,
            estimated_position: initial_pos,
            last_velocity_mps: Vec3::default(),
        })
    }

    /// Resets blackout timer and refreshes position and velocity from a valid RF fix.
    pub fn record_link_fix(
        &mut self,
        position: Vec3,
        velocity_mps: Vec3,
    ) -> Result<(), BlackoutError> {
        if !is_finite_vec3(position) || !is_finite_vec3(velocity_mps) {
            return Err(BlackoutError::InvalidInput);
        }
        self.elapsed_blackout_s = 0.0;
        self.estimated_position = position;
        self.last_velocity_mps = velocity_mps;
        Ok(())
    }

    /// Advances blackout timer by `dt_s`, propagates dead-reckoning, and returns a snapshot.
    pub fn step_blackout(&mut self, dt_s: f64) -> Result<BlackoutSnapshot, BlackoutError> {
        let next_pos =
            propagate_dead_reckoning(self.estimated_position, self.last_velocity_mps, dt_s)?;
        self.estimated_position = next_pos;
        self.elapsed_blackout_s += dt_s;
        self.snapshot()
    }

    /// Returns the current blackout phase, elapsed duration, and drift uncertainty.
    pub fn snapshot(&self) -> Result<BlackoutSnapshot, BlackoutError> {
        Ok(BlackoutSnapshot {
            phase: classify_blackout_phase(self.elapsed_blackout_s, &self.config)?,
            elapsed_blackout_s: self.elapsed_blackout_s,
            estimated_position: self.estimated_position,
            drift_radius_m: compute_drift_radius(self.elapsed_blackout_s, &self.config)?,
        })
    }

    /// Selects the nearest safe rally point from the tracker's current estimate and drift.
    pub fn select_fallback_rally(
        &self,
        rallies: &[RallyPoint],
        jam_zones: &[JamZone],
    ) -> Result<RallySelection, BlackoutError> {
        let drift = compute_drift_radius(self.elapsed_blackout_s, &self.config)?;
        select_nearest_safe_rally(
            self.estimated_position,
            drift,
            rallies,
            jam_zones,
            &self.config,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_validation_rejects_invalid_bounds() {
        assert!(BlackoutConfig::default().validate().is_ok());
        let bad_order = BlackoutConfig {
            degraded_timeout_s: 12.0,
            blackout_timeout_s: 10.0,
            ..Default::default()
        };
        assert_eq!(bad_order.validate(), Err(BlackoutError::InvalidConfig));
        let bad_cap = BlackoutConfig {
            base_uncertainty_m: 10.0,
            max_drift_radius_m: 5.0,
            ..Default::default()
        };
        assert_eq!(bad_cap.validate(), Err(BlackoutError::InvalidConfig));
        let nan_rate = BlackoutConfig {
            drift_rate_mps: f64::NAN,
            ..Default::default()
        };
        assert_eq!(nan_rate.validate(), Err(BlackoutError::InvalidConfig));
    }

    #[test]
    fn tracker_tracks_phases_and_resets_on_link_recovery() {
        let cfg = BlackoutConfig {
            degraded_timeout_s: 2.0,
            blackout_timeout_s: 5.0,
            base_uncertainty_m: 1.0,
            drift_rate_mps: 2.0,
            max_drift_radius_m: 12.0,
            min_rally_clearance_m: 5.0,
        };
        let mut tracker = BlackoutTracker::new(cfg, Vec3::new(0.0, 0.0, 10.0)).unwrap();
        tracker
            .record_link_fix(Vec3::new(10.0, 0.0, 20.0), Vec3::new(4.0, 0.0, 0.0))
            .unwrap();
        assert_eq!(
            tracker.step_blackout(1.0).unwrap().phase,
            BlackoutPhase::Nominal
        );
        let degraded = tracker.step_blackout(1.5).unwrap();
        assert_eq!(degraded.phase, BlackoutPhase::Degraded);
        assert!((degraded.drift_radius_m - 6.0).abs() < 1e-9);
        let blackout = tracker.step_blackout(4.0).unwrap();
        assert_eq!(blackout.phase, BlackoutPhase::Blackout);
        assert!((blackout.drift_radius_m - 12.0).abs() < 1e-9);
        assert_eq!(blackout.estimated_position, Vec3::new(36.0, 0.0, 20.0));
        tracker
            .record_link_fix(Vec3::new(35.0, 1.0, 20.0), Vec3::default())
            .unwrap();
        let recovered = tracker.snapshot().unwrap();
        assert_eq!(recovered.phase, BlackoutPhase::Nominal);
        assert!((recovered.drift_radius_m - 1.0).abs() < 1e-9);
    }

    #[test]
    fn invalid_inputs_return_error() {
        let cfg = BlackoutConfig::default();
        assert_eq!(
            propagate_dead_reckoning(Vec3::default(), Vec3::new(1.0, 0.0, 0.0), -0.5),
            Err(BlackoutError::InvalidInput)
        );
        assert_eq!(
            compute_drift_radius(f64::INFINITY, &cfg),
            Err(BlackoutError::InvalidInput)
        );
        assert_eq!(
            BlackoutTracker::new(cfg, Vec3::new(f64::NAN, 0.0, 0.0)),
            Err(BlackoutError::InvalidInput)
        );
    }

    #[test]
    fn select_nearest_safe_rally_avoids_jam_zones_and_margins() {
        let cfg = BlackoutConfig {
            min_rally_clearance_m: 10.0,
            ..Default::default()
        };
        let mut tracker = BlackoutTracker::new(cfg, Vec3::default()).unwrap();
        tracker
            .record_link_fix(Vec3::new(0.0, 0.0, 20.0), Vec3::new(2.0, 0.0, 0.0))
            .unwrap();
        let snap = tracker.step_blackout(5.0).unwrap();
        let jam = JamZone::new(Vec3::new(15.0, 0.0, 20.0), 12.0, 0.8);
        let rallies = [
            RallyPoint {
                id: 1,
                position: Vec3::new(20.0, 0.0, 20.0),
                safe_radius_m: 30.0,
            },
            RallyPoint {
                id: 2,
                position: Vec3::new(45.0, 0.0, 20.0),
                safe_radius_m: 25.0,
            },
            RallyPoint {
                id: 3,
                position: Vec3::new(90.0, 0.0, 20.0),
                safe_radius_m: 40.0,
            },
        ];
        let picked = tracker.select_fallback_rally(&rallies, &[jam]).unwrap();
        assert_eq!(picked.rally_id, 2);
        assert!((picked.distance_m - 35.0).abs() < 1e-9);
        assert!((picked.clearance_margin_m - (18.0 - snap.drift_radius_m)).abs() < 1e-9);
    }

    #[test]
    fn select_rally_breaks_ties_and_handles_no_safe_candidate() {
        let cfg = BlackoutConfig {
            min_rally_clearance_m: 5.0,
            ..Default::default()
        };
        let rallies = [
            RallyPoint {
                id: 7,
                position: Vec3::new(0.0, 50.0, 0.0),
                safe_radius_m: 12.0,
            },
            RallyPoint {
                id: 4,
                position: Vec3::new(0.0, -50.0, 0.0),
                safe_radius_m: 20.0,
            },
        ];
        let picked = select_nearest_safe_rally(Vec3::default(), 2.0, &rallies, &[], &cfg).unwrap();
        assert_eq!(picked.rally_id, 4);
        let jam_all = JamZone::new(Vec3::default(), 200.0, 1.0);
        assert_eq!(
            select_nearest_safe_rally(Vec3::default(), 2.0, &rallies, &[jam_all], &cfg),
            Err(BlackoutError::NoSafeRallyPoint)
        );
    }

    #[test]
    fn select_rally_blocks_infinite_jam_zone_and_rejects_nan_zones() {
        let cfg = BlackoutConfig::default();
        let rally = [RallyPoint {
            id: 1,
            position: Vec3::new(100.0, 0.0, 0.0),
            safe_radius_m: 20.0,
        }];
        let inf_zone = JamZone::new(Vec3::default(), f64::INFINITY, 1.0);
        assert_eq!(
            select_nearest_safe_rally(Vec3::default(), 2.0, &rally, &[inf_zone], &cfg),
            Err(BlackoutError::NoSafeRallyPoint)
        );
        let nan_center = JamZone::new(Vec3::new(f64::NAN, 0.0, 0.0), 10.0, 1.0);
        assert_eq!(
            select_nearest_safe_rally(Vec3::default(), 2.0, &rally, &[nan_center], &cfg),
            Err(BlackoutError::InvalidInput)
        );
        let nan_radius = JamZone {
            center: Vec3::default(),
            radius: f64::NAN,
            loss_prob: 1.0,
        };
        assert_eq!(
            select_nearest_safe_rally(Vec3::default(), 2.0, &rally, &[nan_radius], &cfg),
            Err(BlackoutError::InvalidInput)
        );
        let nan_loss = JamZone::new(Vec3::default(), 10.0, f64::NAN);
        assert_eq!(
            select_nearest_safe_rally(Vec3::default(), 2.0, &rally, &[nan_loss], &cfg),
            Err(BlackoutError::InvalidInput)
        );
    }
}
