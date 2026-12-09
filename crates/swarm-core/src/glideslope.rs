//! Precision approach, flare profile, and go-around glideslope controller.

use crate::vec3::Vec3;

/// Errors returned by glideslope validation and guidance computation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GlideslopeError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    NonPositiveValue,
    DegenerateApproach,
}

/// Active phase of the precision approach and landing controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApproachPhase {
    Glideslope,
    Flare,
    Touchdown,
    GoAround,
}

/// Reason a missed-approach go-around maneuver was triggered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GoAroundReason {
    VerticalDeviation,
    LateralDeviation,
    Overshoot,
    UnstableAtDecisionHeight,
}

/// Tuning and envelope parameters for precision glideslope and flare control.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlideslopeConfig {
    pub glideslope_angle_rad: f64,
    pub flare_altitude_m: f64,
    pub touchdown_altitude_m: f64,
    pub flare_tau_s: f64,
    pub flare_sink_rate_mps: f64,
    pub max_descent_rate_mps: f64,
    pub max_climb_rate_mps: f64,
    pub altitude_gain: f64,
    pub lateral_gain: f64,
    pub max_lateral_vel_mps: f64,
    pub max_vertical_dev_m: f64,
    pub max_lateral_dev_m: f64,
    pub decision_height_m: f64,
    pub overshoot_margin_m: f64,
    pub go_around_climb_mps: f64,
}

impl Default for GlideslopeConfig {
    fn default() -> Self {
        Self {
            glideslope_angle_rad: 5.0_f64.to_radians(),
            flare_altitude_m: 6.0,
            touchdown_altitude_m: 0.25,
            flare_tau_s: 2.0,
            flare_sink_rate_mps: 0.4,
            max_descent_rate_mps: 4.5,
            max_climb_rate_mps: 3.0,
            altitude_gain: 0.8,
            lateral_gain: 0.6,
            max_lateral_vel_mps: 5.0,
            max_vertical_dev_m: 4.0,
            max_lateral_dev_m: 5.0,
            decision_height_m: 3.0,
            overshoot_margin_m: 3.0,
            go_around_climb_mps: 2.5,
        }
    }
}

/// 3D approach corridor anchored by an initial approach fix and touchdown aim point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ApproachGeometry {
    pub initial_fix: Vec3,
    pub touchdown: Vec3,
}

impl ApproachGeometry {
    /// Validates approach endpoints and returns the horizontal unit course vector.
    pub fn course_unit_xy(&self) -> Result<Vec3, GlideslopeError> {
        let coords = [
            self.initial_fix.x,
            self.initial_fix.y,
            self.initial_fix.z,
            self.touchdown.x,
            self.touchdown.y,
            self.touchdown.z,
        ];
        if coords.iter().any(|v| !v.is_finite()) {
            return Err(GlideslopeError::NonFiniteInput);
        }
        let dx = self.touchdown.x - self.initial_fix.x;
        let dy = self.touchdown.y - self.initial_fix.y;
        let horiz = dx.hypot(dy);
        if horiz < 1e-6 {
            return Err(GlideslopeError::DegenerateApproach);
        }
        Ok(Vec3::new(dx / horiz, dy / horiz, 0.0))
    }
}

impl GlideslopeConfig {
    /// Validates physical bounds and approach envelope limits.
    pub fn validate(&self) -> Result<(), GlideslopeError> {
        let pos = [
            self.glideslope_angle_rad,
            self.flare_altitude_m,
            self.touchdown_altitude_m,
            self.flare_tau_s,
            self.flare_sink_rate_mps,
            self.max_descent_rate_mps,
            self.max_climb_rate_mps,
            self.max_lateral_vel_mps,
            self.max_vertical_dev_m,
            self.max_lateral_dev_m,
            self.decision_height_m,
            self.overshoot_margin_m,
            self.go_around_climb_mps,
        ];
        if pos.iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err(GlideslopeError::InvalidConfig(
                "bounds must be positive and finite",
            ));
        }
        if !self.altitude_gain.is_finite()
            || self.altitude_gain < 0.0
            || !self.lateral_gain.is_finite()
            || self.lateral_gain < 0.0
        {
            return Err(GlideslopeError::InvalidConfig("gains must be non-negative"));
        }
        if self.glideslope_angle_rad >= std::f64::consts::FRAC_PI_2 {
            return Err(GlideslopeError::InvalidConfig(
                "glideslope_angle_rad must be < pi/2",
            ));
        }
        if self.touchdown_altitude_m >= self.flare_altitude_m {
            return Err(GlideslopeError::InvalidConfig(
                "touchdown_altitude_m must be < flare_altitude_m",
            ));
        }
        if self.flare_sink_rate_mps > self.max_descent_rate_mps {
            return Err(GlideslopeError::InvalidConfig(
                "flare_sink_rate_mps exceeds max_descent_rate_mps",
            ));
        }
        Ok(())
    }
}

/// 3D glideslope tracking errors relative to the nominal approach beam.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlideslopeErrorMetrics {
    pub along_track_rem_m: f64,
    /// Signed cross-track error in meters (positive to the right of the inbound course).
    pub cross_track_err_m: f64,
    pub agl_m: f64,
    pub reference_alt_m: f64,
    pub vertical_err_m: f64,
    pub total_err_3d_m: f64,
}

/// Computes 3D glideslope cross-track, vertical, and along-track errors.
pub fn compute_glideslope_error(
    pos: Vec3,
    geom: &ApproachGeometry,
    cfg: &GlideslopeConfig,
) -> Result<GlideslopeErrorMetrics, GlideslopeError> {
    cfg.validate()?;
    if ![pos.x, pos.y, pos.z].iter().all(|v| v.is_finite()) {
        return Err(GlideslopeError::NonFiniteInput);
    }
    let course = geom.course_unit_xy()?;
    let to_td_x = geom.touchdown.x - pos.x;
    let to_td_y = geom.touchdown.y - pos.y;
    let along_track_rem_m = to_td_x * course.x + to_td_y * course.y;
    let cross_track_err_m = -to_td_x * course.y + to_td_y * course.x;
    let agl_m = pos.z - geom.touchdown.z;
    let reference_alt_m = along_track_rem_m.max(0.0) * cfg.glideslope_angle_rad.tan();
    let vertical_err_m = agl_m - reference_alt_m;
    let total_err_3d_m = cross_track_err_m.hypot(vertical_err_m);
    Ok(GlideslopeErrorMetrics {
        along_track_rem_m,
        cross_track_err_m,
        agl_m,
        reference_alt_m,
        vertical_err_m,
        total_err_3d_m,
    })
}

/// Evaluates the exponential flare altitude (AGL m) and vertical rate (m/s) at time `t_s`.
pub fn flare_vertical_profile(
    t_since_flare_s: f64,
    entry_agl_m: f64,
    cfg: &GlideslopeConfig,
) -> Result<(f64, f64), GlideslopeError> {
    cfg.validate()?;
    if !t_since_flare_s.is_finite() || !entry_agl_m.is_finite() {
        return Err(GlideslopeError::NonFiniteInput);
    }
    if t_since_flare_s < 0.0 || entry_agl_m < 0.0 {
        return Err(GlideslopeError::NonPositiveValue);
    }
    let h_bias = cfg.touchdown_altitude_m - cfg.flare_tau_s * cfg.flare_sink_rate_mps;
    let decay = (-t_since_flare_s / cfg.flare_tau_s).exp();
    let span = entry_agl_m - h_bias;
    let raw_alt = h_bias + span * decay;
    let vz = if raw_alt <= cfg.touchdown_altitude_m {
        -cfg.flare_sink_rate_mps
    } else {
        -(span / cfg.flare_tau_s) * decay
    };
    Ok((raw_alt.max(cfg.touchdown_altitude_m), vz))
}

/// Computes bounded vertical velocity command (m/s) for glideslope or flare.
pub fn compute_descent_rate_cmd(
    metrics: &GlideslopeErrorMetrics,
    forward_speed_mps: f64,
    cfg: &GlideslopeConfig,
) -> Result<f64, GlideslopeError> {
    cfg.validate()?;
    if ![forward_speed_mps, metrics.agl_m, metrics.vertical_err_m]
        .iter()
        .all(|v| v.is_finite())
    {
        return Err(GlideslopeError::NonFiniteInput);
    }
    if forward_speed_mps < 0.0 {
        return Err(GlideslopeError::NonPositiveValue);
    }
    if metrics.agl_m <= cfg.flare_altitude_m {
        let span = cfg.flare_altitude_m - cfg.touchdown_altitude_m;
        let alpha = ((metrics.agl_m - cfg.touchdown_altitude_m) / span).clamp(0.0, 1.0);
        let gs_sink = forward_speed_mps * cfg.glideslope_angle_rad.tan();
        let target_sink =
            cfg.flare_sink_rate_mps + alpha * (gs_sink - cfg.flare_sink_rate_mps).max(0.0);
        return Ok((-target_sink).clamp(-cfg.max_descent_rate_mps, 0.0));
    }
    let nominal_vz = -forward_speed_mps * cfg.glideslope_angle_rad.tan();
    let corr = -cfg.altitude_gain * metrics.vertical_err_m;
    Ok((nominal_vz + corr).clamp(-cfg.max_descent_rate_mps, cfg.max_climb_rate_mps))
}

/// Evaluates whether approach deviations or overshoot require a go-around.
pub fn should_trigger_go_around(
    metrics: &GlideslopeErrorMetrics,
    cfg: &GlideslopeConfig,
) -> Result<Option<GoAroundReason>, GlideslopeError> {
    cfg.validate()?;
    let vals = [
        metrics.along_track_rem_m,
        metrics.cross_track_err_m,
        metrics.agl_m,
        metrics.vertical_err_m,
    ];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(GlideslopeError::NonFiniteInput);
    }
    if metrics.along_track_rem_m < -cfg.overshoot_margin_m {
        return Ok(Some(GoAroundReason::Overshoot));
    }
    if metrics.cross_track_err_m.abs() > cfg.max_lateral_dev_m {
        return Ok(Some(GoAroundReason::LateralDeviation));
    }
    if metrics.vertical_err_m < -cfg.max_vertical_dev_m
        || (metrics.agl_m > cfg.flare_altitude_m && metrics.vertical_err_m > cfg.max_vertical_dev_m)
    {
        return Ok(Some(GoAroundReason::VerticalDeviation));
    }
    if metrics.agl_m <= cfg.decision_height_m
        && metrics.agl_m > cfg.touchdown_altitude_m
        && (metrics.cross_track_err_m.abs() > cfg.max_lateral_dev_m * 0.75
            || (metrics.agl_m > cfg.flare_altitude_m
                && metrics.vertical_err_m < -cfg.max_vertical_dev_m * 0.5))
    {
        return Ok(Some(GoAroundReason::UnstableAtDecisionHeight));
    }
    Ok(None)
}

/// Velocity and phase command produced by the glideslope controller.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlideslopeCommand {
    pub phase: ApproachPhase,
    pub velocity_cmd: Vec3,
    pub vertical_err_m: f64,
    /// Signed cross-track error in meters (positive to the right of the inbound course).
    pub cross_track_err_m: f64,
    pub go_around_reason: Option<GoAroundReason>,
}

/// Stateful precision approach, flare, and go-around glideslope controller.
#[derive(Debug, Clone)]
pub struct GlideslopeController {
    config: GlideslopeConfig,
    geom: ApproachGeometry,
    phase: ApproachPhase,
    go_around_reason: Option<GoAroundReason>,
}

impl GlideslopeController {
    pub fn new(config: GlideslopeConfig, geom: ApproachGeometry) -> Result<Self, GlideslopeError> {
        config.validate()?;
        geom.course_unit_xy()?;
        Ok(Self {
            config,
            geom,
            phase: ApproachPhase::Glideslope,
            go_around_reason: None,
        })
    }

    pub fn phase(&self) -> ApproachPhase {
        self.phase
    }
    pub fn go_around_reason(&self) -> Option<GoAroundReason> {
        self.go_around_reason
    }

    pub fn reset(&mut self) {
        self.phase = ApproachPhase::Glideslope;
        self.go_around_reason = None;
    }

    fn update_phase(&mut self, metrics: &GlideslopeErrorMetrics) -> Result<(), GlideslopeError> {
        if self.phase == ApproachPhase::GoAround {
            return Ok(());
        }
        if let Some(reason) = should_trigger_go_around(metrics, &self.config)? {
            self.phase = ApproachPhase::GoAround;
            self.go_around_reason = Some(reason);
        } else if metrics.agl_m <= self.config.touchdown_altitude_m {
            self.phase = ApproachPhase::Touchdown;
        } else if metrics.agl_m <= self.config.flare_altitude_m {
            self.phase = ApproachPhase::Flare;
        } else {
            self.phase = ApproachPhase::Glideslope;
        }
        Ok(())
    }
}

impl GlideslopeController {
    /// Advances approach guidance and returns the bounded 3D velocity command.
    pub fn step(
        &mut self,
        pos: Vec3,
        approach_speed_mps: f64,
    ) -> Result<GlideslopeCommand, GlideslopeError> {
        if !approach_speed_mps.is_finite() {
            return Err(GlideslopeError::NonFiniteInput);
        }
        if approach_speed_mps < 0.0 {
            return Err(GlideslopeError::NonPositiveValue);
        }
        let metrics = compute_glideslope_error(pos, &self.geom, &self.config)?;
        let course = self.geom.course_unit_xy()?;
        self.update_phase(&metrics)?;
        let velocity_cmd = match self.phase {
            ApproachPhase::GoAround => course.scale(approach_speed_mps).add(Vec3::new(
                0.0,
                0.0,
                self.config.go_around_climb_mps,
            )),
            ApproachPhase::Touchdown => Vec3::default(),
            ApproachPhase::Glideslope | ApproachPhase::Flare => {
                let vz = compute_descent_rate_cmd(&metrics, approach_speed_mps, &self.config)?;
                let lat = (-self.config.lateral_gain * metrics.cross_track_err_m).clamp(
                    -self.config.max_lateral_vel_mps,
                    self.config.max_lateral_vel_mps,
                );
                let forward_speed = if self.phase == ApproachPhase::Flare {
                    if metrics.along_track_rem_m <= 0.0 {
                        0.0
                    } else {
                        let h_rem = (metrics.agl_m - self.config.touchdown_altitude_m).max(1e-3);
                        let sink = (-vz).max(self.config.flare_sink_rate_mps);
                        approach_speed_mps.min(metrics.along_track_rem_m * sink / h_rem)
                    }
                } else {
                    approach_speed_mps
                };
                course
                    .scale(forward_speed)
                    .add(Vec3::new(course.y * lat, -course.x * lat, vz))
            }
        };
        Ok(GlideslopeCommand {
            phase: self.phase,
            velocity_cmd,
            vertical_err_m: metrics.vertical_err_m,
            cross_track_err_m: metrics.cross_track_err_m,
            go_around_reason: self.go_around_reason,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_geom() -> ApproachGeometry {
        ApproachGeometry {
            initial_fix: Vec3::new(-200.0, 0.0, 20.0),
            touchdown: Vec3::new(0.0, 0.0, 0.0),
        }
    }

    #[test]
    fn config_and_geometry_validation_rejects_invalid_inputs() {
        let mut cfg = GlideslopeConfig::default();
        assert!(cfg.validate().is_ok());
        cfg.flare_altitude_m = 0.2;
        assert_eq!(
            cfg.validate(),
            Err(GlideslopeError::InvalidConfig(
                "touchdown_altitude_m must be < flare_altitude_m"
            ))
        );
        let bad_geom = ApproachGeometry {
            initial_fix: Vec3::new(1.0, 2.0, 5.0),
            touchdown: Vec3::new(1.0, 2.0, 0.0),
        };
        assert_eq!(
            bad_geom.course_unit_xy(),
            Err(GlideslopeError::DegenerateApproach)
        );
    }

    #[test]
    fn glideslope_error_measures_vertical_and_lateral_offsets() {
        let cfg = GlideslopeConfig::default();
        let geom = test_geom();
        let on_beam_z = 100.0 * cfg.glideslope_angle_rad.tan();
        let on_beam =
            compute_glideslope_error(Vec3::new(-100.0, 0.0, on_beam_z), &geom, &cfg).unwrap();
        assert!((on_beam.along_track_rem_m - 100.0).abs() < 1e-9);
        assert!(on_beam.total_err_3d_m < 1e-9);

        let off_beam =
            compute_glideslope_error(Vec3::new(-100.0, -3.0, on_beam_z + 4.0), &geom, &cfg)
                .unwrap();
        assert!((off_beam.cross_track_err_m - 3.0).abs() < 1e-9);
        assert!((off_beam.vertical_err_m - 4.0).abs() < 1e-9);
        assert!((off_beam.total_err_3d_m - 5.0).abs() < 1e-9);
    }

    #[test]
    fn flare_profile_and_descent_rate_smoothly_reduce_sink() {
        let cfg = GlideslopeConfig::default();
        let (h0, vz0) = flare_vertical_profile(0.0, cfg.flare_altitude_m, &cfg).unwrap();
        let (h_end, vz_end) = flare_vertical_profile(12.0, cfg.flare_altitude_m, &cfg).unwrap();
        assert!((h0 - cfg.flare_altitude_m).abs() < 1e-9);
        assert!(vz0 < -cfg.flare_sink_rate_mps);
        assert!((h_end - cfg.touchdown_altitude_m).abs() < 1e-9);
        assert!((vz_end + cfg.flare_sink_rate_mps).abs() < 1e-9);

        let geom = test_geom();
        let high = compute_glideslope_error(Vec3::new(-100.0, 0.0, 12.0), &geom, &cfg).unwrap();
        let cmd_vz = compute_descent_rate_cmd(&high, 12.0, &cfg).unwrap();
        assert!(cmd_vz < -12.0 * cfg.glideslope_angle_rad.tan());
    }

    #[test]
    fn go_around_triggers_and_closed_loop_approach_lands() {
        let cfg = GlideslopeConfig::default();
        let geom = test_geom();
        let overshoot = compute_glideslope_error(Vec3::new(5.0, 0.0, 2.0), &geom, &cfg).unwrap();
        assert_eq!(
            should_trigger_go_around(&overshoot, &cfg).unwrap(),
            Some(GoAroundReason::Overshoot)
        );
        let lat_err = compute_glideslope_error(Vec3::new(-50.0, 6.5, 4.5), &geom, &cfg).unwrap();
        assert_eq!(
            should_trigger_go_around(&lat_err, &cfg).unwrap(),
            Some(GoAroundReason::LateralDeviation)
        );
        let dh_err = compute_glideslope_error(Vec3::new(-30.0, -4.0, 2.5), &geom, &cfg).unwrap();
        assert_eq!(
            should_trigger_go_around(&dh_err, &cfg).unwrap(),
            Some(GoAroundReason::UnstableAtDecisionHeight)
        );

        let mut ctrl = GlideslopeController::new(cfg, geom).unwrap();
        let mut pos = Vec3::new(-120.0, 2.0, 120.0 * cfg.glideslope_angle_rad.tan() + 1.5);
        let mut saw_flare = false;
        for _ in 0..800 {
            let spd = if ctrl.phase() == ApproachPhase::Flare {
                4.5
            } else {
                12.0
            };
            let cmd = ctrl.step(pos, spd).unwrap();
            saw_flare |= cmd.phase == ApproachPhase::Flare;
            if cmd.phase == ApproachPhase::Touchdown {
                break;
            }
            pos = pos.add(cmd.velocity_cmd.scale(0.05));
        }
        assert!(saw_flare);
        assert_eq!(ctrl.phase(), ApproachPhase::Touchdown);
        assert!(pos.y.abs() < 0.2);
    }

    #[test]
    fn constant_speed_approach_lands_without_flare_overshoot() {
        let cfg = GlideslopeConfig::default();
        let geom = ApproachGeometry {
            initial_fix: Vec3::new(-400.0, 0.0, 35.0),
            touchdown: Vec3::new(0.0, 0.0, 0.0),
        };
        for &speed in &[6.0, 10.0, 12.0, 15.0] {
            let mut ctrl = GlideslopeController::new(cfg, geom).unwrap();
            let mut pos = Vec3::new(-300.0, 1.0, 300.0 * cfg.glideslope_angle_rad.tan());
            let mut saw_flare = false;
            for _ in 0..4000 {
                let cmd = ctrl.step(pos, speed).unwrap();
                saw_flare |= cmd.phase == ApproachPhase::Flare;
                if cmd.phase == ApproachPhase::Touchdown || cmd.phase == ApproachPhase::GoAround {
                    break;
                }
                pos = pos.add(cmd.velocity_cmd.scale(0.02));
            }
            assert!(saw_flare, "speed={speed} never entered flare");
            assert_eq!(
                ctrl.phase(),
                ApproachPhase::Touchdown,
                "speed={speed} ended in {:?} ({:?}) at ({:.2}, {:.2}, {:.2})",
                ctrl.phase(),
                ctrl.go_around_reason(),
                pos.x,
                pos.y,
                pos.z,
            );
            assert!(pos.x.abs() <= 0.5, "speed={speed} landed at x={:.2}", pos.x);
            assert!(pos.y.abs() < 0.2, "speed={speed} landed at y={:.2}", pos.y);
        }
    }
}
