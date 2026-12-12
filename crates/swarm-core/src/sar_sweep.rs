//! Adaptive Search and Rescue (SAR) sweep planner with wind drift compensation and POD coverage.

use std::fmt;

use crate::vec3::Vec3;

/// Errors returned by SAR sweep configuration validation and planning.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SarSweepError {
    NonFiniteInput,
    InvalidConfig(&'static str),
    ExcessiveWind,
    ExcessiveDrift,
}

impl fmt::Display for SarSweepError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteInput => write!(f, "SAR sweep inputs must be finite"),
            Self::InvalidConfig(msg) => write!(f, "invalid SAR sweep config: {msg}"),
            Self::ExcessiveWind => write!(f, "wind exceeds cruise airspeed margin"),
            Self::ExcessiveDrift => write!(f, "drift exceeds achievable intercept groundspeed"),
        }
    }
}

impl std::error::Error for SarSweepError {}

/// Supported SAR search pattern geometries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SweepPattern {
    ExpandingSquare,
    ParallelTrack,
}

/// Configuration for adaptive SAR sweep planning and drift compensation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SarSweepConfig {
    pub datum_enu_m: Vec3,
    pub pattern: SweepPattern,
    pub sweep_width_m: f64,
    pub track_spacing_m: f64,
    pub target_pod: f64,
    pub search_radius_m: f64,
    pub cross_track_extent_m: f64,
    pub heading_rad: f64,
    pub cruise_airspeed_mps: f64,
    pub wind_enu_mps: Vec3,
    pub drift_velocity_mps: Vec3,
    pub adaptive_refinement: bool,
    pub max_waypoints: usize,
}

impl Default for SarSweepConfig {
    fn default() -> Self {
        Self {
            datum_enu_m: Vec3::new(0.0, 0.0, 50.0),
            pattern: SweepPattern::ExpandingSquare,
            sweep_width_m: 40.0,
            track_spacing_m: 40.0,
            target_pod: 0.75,
            search_radius_m: 200.0,
            cross_track_extent_m: 200.0,
            heading_rad: 0.0,
            cruise_airspeed_mps: 15.0,
            wind_enu_mps: Vec3::default(),
            drift_velocity_mps: Vec3::default(),
            adaptive_refinement: true,
            max_waypoints: 256,
        }
    }
}

/// Ground-stabilized SAR waypoint with wind crab kinematics and leg POD.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepWaypoint {
    pub position_enu_m: Vec3,
    pub eta_s: f64,
    pub track_heading_rad: f64,
    pub air_heading_rad: f64,
    pub crab_angle_rad: f64,
    pub groundspeed_mps: f64,
    pub leg_pod: f64,
}

/// Complete SAR sweep plan with POD coverage and drift summary.
#[derive(Debug, Clone, PartialEq)]
pub struct SweepPlan {
    pub pattern: SweepPattern,
    pub waypoints: Vec<SweepWaypoint>,
    pub effective_spacing_m: f64,
    pub single_pass_pod: f64,
    pub cumulative_pod: f64,
    pub total_distance_m: f64,
    pub total_duration_s: f64,
    pub total_drift_offset_m: Vec3,
}

fn is_finite_vec3(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

impl SarSweepConfig {
    /// Validates datum, geometry, POD target, and kinematic limits.
    pub fn validate(&self) -> Result<(), SarSweepError> {
        let scalars = [
            self.sweep_width_m,
            self.track_spacing_m,
            self.target_pod,
            self.search_radius_m,
            self.cross_track_extent_m,
            self.heading_rad,
            self.cruise_airspeed_mps,
        ];
        if !is_finite_vec3(self.datum_enu_m)
            || !is_finite_vec3(self.wind_enu_mps)
            || !is_finite_vec3(self.drift_velocity_mps)
            || scalars.iter().any(|v| !v.is_finite())
        {
            return Err(SarSweepError::NonFiniteInput);
        }
        if self.sweep_width_m <= 0.0 || self.track_spacing_m <= 0.0 {
            return Err(SarSweepError::InvalidConfig(
                "sweep width and spacing must be > 0",
            ));
        }
        if self.search_radius_m <= 0.0 || self.cross_track_extent_m <= 0.0 {
            return Err(SarSweepError::InvalidConfig("search extents must be > 0"));
        }
        if self.cruise_airspeed_mps <= 0.0
            || !(0.0..1.0).contains(&self.target_pod)
            || self.target_pod == 0.0
        {
            return Err(SarSweepError::InvalidConfig(
                "invalid airspeed or target POD",
            ));
        }
        if self.max_waypoints < 2 {
            return Err(SarSweepError::InvalidConfig("max_waypoints must be >= 2"));
        }
        if self.wind_enu_mps.x.hypot(self.wind_enu_mps.y) >= self.cruise_airspeed_mps {
            return Err(SarSweepError::ExcessiveWind);
        }
        Ok(())
    }
}

/// Computes IAMSAR coverage factor `W / S` for sweep width and track spacing.
pub fn compute_coverage_factor(sweep_width_m: f64, track_spacing_m: f64) -> f64 {
    if !sweep_width_m.is_finite()
        || !track_spacing_m.is_finite()
        || sweep_width_m <= 0.0
        || track_spacing_m <= 0.0
    {
        return 0.0;
    }
    sweep_width_m / track_spacing_m
}

/// Computes single-pass Probability of Detection using the exponential sweep model.
pub fn compute_single_pass_pod(sweep_width_m: f64, track_spacing_m: f64) -> f64 {
    let coverage = compute_coverage_factor(sweep_width_m, track_spacing_m);
    if coverage <= 0.0 {
        return 0.0;
    }
    (1.0 - (-coverage).exp()).clamp(0.0, 1.0)
}

/// Accumulates independent pass PODs as `1 - prod(1 - pod_i)`.
pub fn compute_cumulative_pod(pass_pods: &[f64]) -> f64 {
    let miss_prob = pass_pods.iter().fold(1.0_f64, |acc, &p| {
        let clamped = if p.is_finite() {
            p.clamp(0.0, 1.0)
        } else {
            0.0
        };
        acc * (1.0 - clamped)
    });
    (1.0 - miss_prob).clamp(0.0, 1.0)
}

/// Computes effective track spacing, tightening toward `target_pod` when adaptive mode is enabled.
pub fn adaptive_track_spacing_m(cfg: &SarSweepConfig) -> f64 {
    if !cfg.adaptive_refinement {
        return cfg.track_spacing_m;
    }
    let req_coverage = -(1.0 - cfg.target_pod.clamp(1e-6, 0.999_999)).ln();
    let req_spacing = cfg.sweep_width_m / req_coverage.max(1e-6);
    let min_spacing = 0.25 * cfg.sweep_width_m;
    cfg.track_spacing_m.min(req_spacing.max(min_spacing))
}

fn wrap_angle_pi(angle_rad: f64) -> f64 {
    let pi = std::f64::consts::PI;
    (angle_rad + pi).rem_euclid(2.0 * pi) - pi
}

/// Solves groundspeed, air heading, and crab angle for a horizontal track vector under wind.
pub fn solve_wind_crab(
    track_dir_xy: [f64; 2],
    airspeed_mps: f64,
    wind_enu_mps: Vec3,
) -> Result<(f64, f64, f64), SarSweepError> {
    let norm = track_dir_xy[0].hypot(track_dir_xy[1]);
    if !norm.is_finite() || norm <= 1e-9 || !airspeed_mps.is_finite() || airspeed_mps <= 0.0 {
        return Err(SarSweepError::InvalidConfig(
            "invalid track direction or airspeed",
        ));
    }
    let (ux, uy) = (track_dir_xy[0] / norm, track_dir_xy[1] / norm);
    let along_wind = wind_enu_mps.x * ux + wind_enu_mps.y * uy;
    let cross_wind = ux * wind_enu_mps.y - uy * wind_enu_mps.x;
    let air_sq = airspeed_mps * airspeed_mps;
    let cross_sq = cross_wind * cross_wind;
    if cross_sq >= air_sq {
        return Err(SarSweepError::ExcessiveWind);
    }
    let groundspeed = (air_sq - cross_sq).sqrt() + along_wind;
    if groundspeed <= 1e-6 {
        return Err(SarSweepError::ExcessiveWind);
    }
    let air_vx = groundspeed * ux - wind_enu_mps.x;
    let air_vy = groundspeed * uy - wind_enu_mps.y;
    let track_heading = uy.atan2(ux);
    let air_heading = air_vy.atan2(air_vx);
    let crab_angle = wrap_angle_pi(air_heading - track_heading);
    Ok((groundspeed, air_heading, crab_angle))
}

fn generate_expanding_square_local(
    spacing_m: f64,
    max_radius_m: f64,
    max_waypoints: usize,
) -> Vec<[f64; 2]> {
    const DIRS: [[f64; 2]; 4] = [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]];
    let mut pts = vec![[0.0, 0.0]];
    let (mut x, mut y) = (0.0, 0.0);
    let mut leg_idx = 0usize;
    while pts.len() < max_waypoints {
        let len = ((leg_idx / 2) + 1) as f64 * spacing_m;
        let dir = DIRS[leg_idx % 4];
        let nx = x + dir[0] * len;
        let ny = y + dir[1] * len;
        if pts.len() > 1 && nx.abs().max(ny.abs()) > max_radius_m + 1e-6 {
            break;
        }
        x = nx;
        y = ny;
        pts.push([x, y]);
        leg_idx += 1;
    }
    pts
}

fn generate_parallel_track_local(
    half_length_m: f64,
    width_m: f64,
    spacing_m: f64,
    max_waypoints: usize,
) -> Vec<[f64; 2]> {
    let lanes = ((width_m / spacing_m).ceil() as usize).max(1);
    let step_y = width_m / lanes as f64;
    let mut pts = Vec::with_capacity((lanes * 2).min(max_waypoints));
    for i in 0..lanes {
        if pts.len() >= max_waypoints {
            break;
        }
        let y = -0.5 * width_m + (i as f64 + 0.5) * step_y;
        let (x0, x1) = if i % 2 == 0 {
            (-half_length_m, half_length_m)
        } else {
            (half_length_m, -half_length_m)
        };
        pts.push([x0, y]);
        if pts.len() < max_waypoints {
            pts.push([x1, y]);
        }
    }
    pts
}

fn rotate_local_to_enu(datum: Vec3, local: [f64; 2], cos_h: f64, sin_h: f64) -> Vec3 {
    Vec3::new(
        datum.x + local[0] * cos_h - local[1] * sin_h,
        datum.y + local[0] * sin_h + local[1] * cos_h,
        datum.z,
    )
}

fn solve_drifted_leg(
    prev_pos: Vec3,
    prev_eta_s: f64,
    base_pos: Vec3,
    cfg: &SarSweepConfig,
    leg_pod: f64,
) -> Result<(SweepWaypoint, f64), SarSweepError> {
    const MAX_ITERS: usize = 1000;
    const DT_TOL: f64 = 1e-12;
    let base_at_prev = base_pos.add(cfg.drift_velocity_mps.scale(prev_eta_s));
    let mut dt = base_at_prev.sub(prev_pos).norm() / cfg.cruise_airspeed_mps;
    let mut target = base_at_prev;
    let (mut gs, mut air_h, mut crab) = (cfg.cruise_airspeed_mps, cfg.heading_rad, 0.0);
    let mut converged = false;
    for _ in 0..MAX_ITERS {
        target = base_pos.add(cfg.drift_velocity_mps.scale(prev_eta_s + dt));
        let delta = target.sub(prev_pos);
        if delta.x.hypot(delta.y) <= 1e-6 {
            return Ok((
                SweepWaypoint {
                    position_enu_m: target,
                    eta_s: prev_eta_s,
                    track_heading_rad: cfg.heading_rad,
                    air_heading_rad: cfg.heading_rad,
                    crab_angle_rad: 0.0,
                    groundspeed_mps: cfg.cruise_airspeed_mps,
                    leg_pod,
                },
                0.0,
            ));
        }
        (gs, air_h, crab) = solve_wind_crab(
            [delta.x, delta.y],
            cfg.cruise_airspeed_mps,
            cfg.wind_enu_mps,
        )?;
        let dt_next = delta.norm() / gs;
        if !dt_next.is_finite() {
            return Err(SarSweepError::ExcessiveDrift);
        }
        let err = (dt_next - dt).abs();
        dt = dt_next;
        if err <= DT_TOL * (1.0 + dt) {
            target = base_pos.add(cfg.drift_velocity_mps.scale(prev_eta_s + dt));
            converged = true;
            break;
        }
    }
    if !converged {
        return Err(SarSweepError::ExcessiveDrift);
    }
    let delta = target.sub(prev_pos);
    let wp = SweepWaypoint {
        position_enu_m: target,
        eta_s: prev_eta_s + dt,
        track_heading_rad: delta.y.atan2(delta.x),
        air_heading_rad: air_h,
        crab_angle_rad: crab,
        groundspeed_mps: gs,
        leg_pod,
    };
    Ok((wp, delta.norm()))
}

/// Generates a wind- and drift-compensated SAR sweep plan with POD metrics.
pub fn plan_sar_sweep(cfg: &SarSweepConfig) -> Result<SweepPlan, SarSweepError> {
    cfg.validate()?;
    let spacing = adaptive_track_spacing_m(cfg);
    let single_pass_pod = compute_single_pass_pod(cfg.sweep_width_m, spacing);
    let local = match cfg.pattern {
        SweepPattern::ExpandingSquare => {
            generate_expanding_square_local(spacing, cfg.search_radius_m, cfg.max_waypoints)
        }
        SweepPattern::ParallelTrack => generate_parallel_track_local(
            cfg.search_radius_m,
            cfg.cross_track_extent_m,
            spacing,
            cfg.max_waypoints,
        ),
    };
    let (sin_h, cos_h) = cfg.heading_rad.sin_cos();
    let base_start = rotate_local_to_enu(cfg.datum_enu_m, local[0], cos_h, sin_h);
    let mut waypoints = Vec::with_capacity(local.len());
    waypoints.push(SweepWaypoint {
        position_enu_m: base_start,
        eta_s: 0.0,
        track_heading_rad: cfg.heading_rad,
        air_heading_rad: cfg.heading_rad,
        crab_angle_rad: 0.0,
        groundspeed_mps: cfg.cruise_airspeed_mps,
        leg_pod: single_pass_pod,
    });
    let mut total_distance_m = 0.0;
    for pt in local.iter().skip(1) {
        let prev = *waypoints.last().expect("at least one waypoint");
        let base_target = rotate_local_to_enu(cfg.datum_enu_m, *pt, cos_h, sin_h);
        let (wp, dist) = solve_drifted_leg(
            prev.position_enu_m,
            prev.eta_s,
            base_target,
            cfg,
            single_pass_pod,
        )?;
        total_distance_m += dist;
        waypoints.push(wp);
    }
    let total_duration_s = waypoints.last().map_or(0.0, |w| w.eta_s);
    Ok(SweepPlan {
        pattern: cfg.pattern,
        waypoints,
        effective_spacing_m: spacing,
        single_pass_pod,
        cumulative_pod: single_pass_pod,
        total_distance_m,
        total_duration_s,
        total_drift_offset_m: cfg.drift_velocity_mps.scale(total_duration_s),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_non_finite_and_excessive_wind_configs() {
        let mut cfg = SarSweepConfig::default();
        assert!(cfg.validate().is_ok());

        cfg.sweep_width_m = f64::NAN;
        assert_eq!(cfg.validate(), Err(SarSweepError::NonFiniteInput));

        cfg = SarSweepConfig::default();
        cfg.target_pod = 1.0;
        assert!(matches!(
            cfg.validate(),
            Err(SarSweepError::InvalidConfig(_))
        ));

        cfg = SarSweepConfig::default();
        cfg.wind_enu_mps = Vec3::new(15.0, 0.0, 0.0);
        assert_eq!(cfg.validate(), Err(SarSweepError::ExcessiveWind));
    }

    #[test]
    fn pod_math_and_adaptive_spacing_tighten_to_target() {
        let pod1 = compute_single_pass_pod(40.0, 40.0);
        assert!((pod1 - (1.0 - (-1.0_f64).exp())).abs() < 1e-9);
        let cum2 = compute_cumulative_pod(&[0.5, 0.5]);
        assert!((cum2 - 0.75).abs() < 1e-9);

        let cfg = SarSweepConfig {
            sweep_width_m: 40.0,
            track_spacing_m: 40.0,
            target_pod: 0.90,
            adaptive_refinement: true,
            ..SarSweepConfig::default()
        };
        let eff = adaptive_track_spacing_m(&cfg);
        assert!(eff < cfg.track_spacing_m);
        assert!(compute_single_pass_pod(cfg.sweep_width_m, eff) >= 0.90 - 1e-6);
    }

    #[test]
    fn expanding_square_grows_two_legs_per_step_and_respects_cap() {
        let cfg = SarSweepConfig {
            pattern: SweepPattern::ExpandingSquare,
            track_spacing_m: 20.0,
            sweep_width_m: 20.0,
            search_radius_m: 60.0,
            adaptive_refinement: false,
            max_waypoints: 8,
            ..SarSweepConfig::default()
        };
        let plan = plan_sar_sweep(&cfg).expect("valid plan");
        assert!(plan.waypoints.len() <= 8);
        assert_eq!(plan.waypoints[0].position_enu_m, cfg.datum_enu_m);
        let d01 = plan.waypoints[1]
            .position_enu_m
            .sub(plan.waypoints[0].position_enu_m)
            .norm();
        let d12 = plan.waypoints[2]
            .position_enu_m
            .sub(plan.waypoints[1].position_enu_m)
            .norm();
        let d23 = plan.waypoints[3]
            .position_enu_m
            .sub(plan.waypoints[2].position_enu_m)
            .norm();
        assert!((d01 - 20.0).abs() < 1e-6);
        assert!((d12 - 20.0).abs() < 1e-6);
        assert!((d23 - 40.0).abs() < 1e-6);
    }

    #[test]
    fn parallel_track_rotates_with_heading_and_covers_extent() {
        let cfg = SarSweepConfig {
            pattern: SweepPattern::ParallelTrack,
            search_radius_m: 50.0,
            cross_track_extent_m: 40.0,
            track_spacing_m: 20.0,
            sweep_width_m: 20.0,
            heading_rad: std::f64::consts::FRAC_PI_2,
            adaptive_refinement: false,
            ..SarSweepConfig::default()
        };
        let plan = plan_sar_sweep(&cfg).expect("valid parallel plan");
        assert_eq!(plan.waypoints.len(), 4);
        let leg = plan.waypoints[1]
            .position_enu_m
            .sub(plan.waypoints[0].position_enu_m);
        assert!(leg.x.abs() < 1e-6);
        assert!((leg.y - 100.0).abs() < 1e-6);
    }

    #[test]
    fn wind_crab_maintains_airspeed_and_datum_drift_shifts_waypoints() {
        let wind = Vec3::new(0.0, 6.0, 0.0);
        let (gs, air_h, crab) = solve_wind_crab([1.0, 0.0], 10.0, wind).expect("valid crab");
        assert!((gs - 8.0).abs() < 1e-9);
        assert!(crab < 0.0);
        let vx = 10.0 * air_h.cos() + wind.x;
        let vy = 10.0 * air_h.sin() + wind.y;
        assert!((vx - gs).abs() < 1e-9);
        assert!(vy.abs() < 1e-9);

        let cfg = SarSweepConfig {
            pattern: SweepPattern::ExpandingSquare,
            track_spacing_m: 30.0,
            sweep_width_m: 30.0,
            search_radius_m: 60.0,
            cruise_airspeed_mps: 15.0,
            wind_enu_mps: Vec3::new(0.0, 3.0, 0.0),
            drift_velocity_mps: Vec3::new(1.0, -0.5, 0.0),
            adaptive_refinement: false,
            ..SarSweepConfig::default()
        };
        let plan = plan_sar_sweep(&cfg).expect("drifted plan");
        assert!(plan.total_duration_s > 0.0);
        assert!((plan.total_drift_offset_m.x - plan.total_duration_s).abs() < 1e-6);
        assert!((plan.total_drift_offset_m.y + 0.5 * plan.total_duration_s).abs() < 1e-6);
        for pair in plan.waypoints.windows(2) {
            let dt = pair[1].eta_s - pair[0].eta_s;
            let dist = pair[1].position_enu_m.sub(pair[0].position_enu_m).norm();
            assert!((dist - pair[1].groundspeed_mps * dt).abs() < 1e-6);
        }
    }

    #[test]
    fn tiny_positive_groundspeed_is_accepted() {
        let wind = Vec3::new(-10.0 + 5e-7, 0.0, 0.0);
        let (gs, air_h, crab) =
            solve_wind_crab([1.0, 0.0], 10.0, wind).expect("tiny groundspeed");
        assert!(gs > 0.0 && gs < 1e-6);
        assert!(air_h.abs() < 1e-12);
        assert!(crab.abs() < 1e-12);
    }

    #[test]
    fn adaptive_track_spacing_does_not_widen_tight_configured_spacing() {
        let tight_high_target = SarSweepConfig {
            sweep_width_m: 40.0,
            track_spacing_m: 5.0,
            target_pod: 0.99,
            adaptive_refinement: true,
            ..SarSweepConfig::default()
        };
        let spacing = adaptive_track_spacing_m(&tight_high_target);
        assert!((spacing - 5.0).abs() < 1e-9);
        assert!(compute_single_pass_pod(40.0, spacing) >= 0.99);

        let tight_low_target = SarSweepConfig {
            sweep_width_m: 40.0,
            track_spacing_m: 8.0,
            target_pod: 0.90,
            adaptive_refinement: true,
            ..SarSweepConfig::default()
        };
        assert!((adaptive_track_spacing_m(&tight_low_target) - 8.0).abs() < 1e-9);

        let wide_high_target = SarSweepConfig {
            sweep_width_m: 40.0,
            track_spacing_m: 40.0,
            target_pod: 0.99,
            adaptive_refinement: true,
            ..SarSweepConfig::default()
        };
        assert!((adaptive_track_spacing_m(&wide_high_target) - 10.0).abs() < 1e-9);
    }

    #[test]
    fn drifted_waypoints_match_datum_at_eta_and_reject_unreachable_drift() {
        let cfg = SarSweepConfig {
            pattern: SweepPattern::ExpandingSquare,
            sweep_width_m: 40.0,
            track_spacing_m: 40.0,
            cruise_airspeed_mps: 10.0,
            drift_velocity_mps: Vec3::new(9.0, 0.0, 0.0),
            adaptive_refinement: false,
            max_waypoints: 12,
            ..SarSweepConfig::default()
        };
        let plan = plan_sar_sweep(&cfg).expect("intercept exists when drift < airspeed");
        let base_pts = generate_expanding_square_local(40.0, cfg.search_radius_m, 12);
        for (wp, local) in plan.waypoints.iter().zip(base_pts.iter()) {
            let expected = Vec3::new(
                cfg.datum_enu_m.x + local[0] + cfg.drift_velocity_mps.x * wp.eta_s,
                cfg.datum_enu_m.y + local[1] + cfg.drift_velocity_mps.y * wp.eta_s,
                cfg.datum_enu_m.z + cfg.drift_velocity_mps.z * wp.eta_s,
            );
            assert!(
                wp.position_enu_m.sub(expected).norm() < 1e-6,
                "waypoint missed drifted datum at eta={}",
                wp.eta_s
            );
        }

        let no_intercept = SarSweepConfig {
            cruise_airspeed_mps: 6.0,
            wind_enu_mps: Vec3::new(-3.0, 0.0, 0.0),
            drift_velocity_mps: Vec3::new(3.5, 0.0, 0.0),
            adaptive_refinement: false,
            max_waypoints: 12,
            ..SarSweepConfig::default()
        };
        assert!(plan_sar_sweep(&no_intercept).is_err());
    }
}
