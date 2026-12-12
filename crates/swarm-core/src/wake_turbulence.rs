//! Wake vortex and rotor wash separation guard for multi-UAV operations.

use crate::vec3::Vec3;

/// Errors returned by wake turbulence validation and geometry queries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WakeError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    InvalidGeometry(&'static str),
}

/// Qualitative wake encounter risk level for a trailing aircraft.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum WakeSeverity {
    Clear,
    Caution,
    Hazardous,
    Severe,
}

/// Physical and safety threshold parameters for wake turbulence guarding.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WakeConfig {
    pub cone_half_angle_rad: f64,
    pub max_wake_length_m: f64,
    pub downwash_sink_ratio: f64,
    pub core_radius_ratio: f64,
    pub decay_distance_m: f64,
    pub caution_velocity_mps: f64,
    pub hazard_velocity_mps: f64,
    pub severe_velocity_mps: f64,
    pub lateral_margin_m: f64,
    pub vertical_margin_m: f64,
}

impl Default for WakeConfig {
    fn default() -> Self {
        Self {
            cone_half_angle_rad: 0.18,
            max_wake_length_m: 120.0,
            downwash_sink_ratio: 0.06,
            core_radius_ratio: 0.05,
            decay_distance_m: 45.0,
            caution_velocity_mps: 1.5,
            hazard_velocity_mps: 3.5,
            severe_velocity_mps: 6.5,
            lateral_margin_m: 2.0,
            vertical_margin_m: 2.5,
        }
    }
}

impl WakeConfig {
    /// Validates geometry angles, decay scales, and velocity thresholds.
    pub fn validate(&self) -> Result<(), WakeError> {
        let vals = [
            self.cone_half_angle_rad,
            self.max_wake_length_m,
            self.downwash_sink_ratio,
            self.core_radius_ratio,
            self.decay_distance_m,
            self.caution_velocity_mps,
            self.hazard_velocity_mps,
            self.severe_velocity_mps,
            self.lateral_margin_m,
            self.vertical_margin_m,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(WakeError::InvalidConfig("config fields must be finite"));
        }
        if self.cone_half_angle_rad <= 0.0
            || self.cone_half_angle_rad >= std::f64::consts::FRAC_PI_2
            || self.max_wake_length_m <= 0.0
            || self.decay_distance_m <= 0.0
            || self.core_radius_ratio <= 0.0
            || self.downwash_sink_ratio < 0.0
            || self.lateral_margin_m < 0.0
            || self.vertical_margin_m < 0.0
        {
            return Err(WakeError::InvalidConfig("invalid wake geometry parameter"));
        }
        if self.caution_velocity_mps <= 0.0
            || self.hazard_velocity_mps <= self.caution_velocity_mps
            || self.severe_velocity_mps <= self.hazard_velocity_mps
        {
            return Err(WakeError::InvalidConfig("velocity thresholds must ascend"));
        }
        Ok(())
    }
}

/// State and aerodynamic wake source parameters of a leading aircraft.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WakeLeader {
    pub position_m: Vec3,
    pub velocity_mps: Vec3,
    pub rotor_span_m: f64,
    pub circulation_m2s: f64,
}

/// Relative position of a trailing drone inside or near a leader wake cone.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WakeGeometry {
    pub axial_dist_m: f64,
    pub radial_dist_m: f64,
    pub lateral_offset_m: f64,
    pub vertical_offset_m: f64,
    pub cone_radius_m: f64,
    pub in_wake_cone: bool,
}

/// Actionable wake encounter assessment and separation advisory.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SeparationAdvisory {
    pub severity: WakeSeverity,
    pub in_wake_cone: bool,
    pub axial_dist_m: f64,
    pub radial_dist_m: f64,
    pub cone_radius_m: f64,
    pub induced_velocity_mps: f64,
    pub safe_lateral_sep_m: f64,
    pub safe_vertical_sep_m: f64,
    pub recommended_lateral_shift_m: f64,
    pub recommended_climb_m: f64,
}

const GRAVITY_MPS2: f64 = 9.80665;
const MIN_WAKE_AIRSPEED_MPS: f64 = 2.0;

fn is_vec_finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

impl WakeLeader {
    /// Validates leader kinematics, span, and non-negative circulation.
    pub fn validate(&self) -> Result<(), WakeError> {
        if !is_vec_finite(self.position_m)
            || !is_vec_finite(self.velocity_mps)
            || !self.rotor_span_m.is_finite()
            || !self.circulation_m2s.is_finite()
        {
            return Err(WakeError::NonFiniteInput);
        }
        if self.rotor_span_m <= 0.0 || self.circulation_m2s < 0.0 {
            return Err(WakeError::InvalidGeometry("span must be positive"));
        }
        Ok(())
    }
}

/// Estimates initial vortex circulation (m^2/s) from weight, speed, and span.
pub fn estimate_circulation_m2s(
    mass_kg: f64,
    airspeed_mps: f64,
    span_m: f64,
    air_density_kgm3: f64,
) -> Result<f64, WakeError> {
    if !mass_kg.is_finite()
        || !airspeed_mps.is_finite()
        || !span_m.is_finite()
        || !air_density_kgm3.is_finite()
    {
        return Err(WakeError::NonFiniteInput);
    }
    if mass_kg <= 0.0 || airspeed_mps < 0.0 || span_m <= 0.0 || air_density_kgm3 <= 0.0 {
        return Err(WakeError::InvalidGeometry(
            "physical wake inputs must be positive",
        ));
    }
    let effective_speed = airspeed_mps.max(MIN_WAKE_AIRSPEED_MPS);
    let vortex_spacing_m = span_m * std::f64::consts::PI / 4.0;
    Ok((mass_kg * GRAVITY_MPS2) / (air_density_kgm3 * effective_speed * vortex_spacing_m))
}

fn wake_axis_and_horiz(vel: Vec3) -> (Vec3, f64) {
    let speed = vel.norm();
    if speed < MIN_WAKE_AIRSPEED_MPS {
        return (Vec3::new(0.0, 0.0, -1.0), 0.0);
    }
    let horiz_frac = (vel.x * vel.x + vel.y * vel.y).sqrt() / speed;
    (vel.scale(-1.0 / speed), horiz_frac)
}

/// Computes 3D wake cone geometry for a trailing drone relative to a leader.
pub fn compute_wake_geometry(
    leader: &WakeLeader,
    follower_pos: Vec3,
    config: &WakeConfig,
) -> Result<WakeGeometry, WakeError> {
    config.validate()?;
    leader.validate()?;
    if !is_vec_finite(follower_pos) {
        return Err(WakeError::NonFiniteInput);
    }
    let (axis, horiz_frac) = wake_axis_and_horiz(leader.velocity_mps);
    let rel = follower_pos.sub(leader.position_m);
    let axial_dist_m = rel.dot(axis);
    let clamped_axial = axial_dist_m.max(0.0);
    let sink_z = -clamped_axial * config.downwash_sink_ratio * horiz_frac;
    let center = leader
        .position_m
        .add(axis.scale(clamped_axial))
        .add(Vec3::new(0.0, 0.0, sink_z));
    let offset = follower_pos.sub(center);
    let perp = offset.sub(axis.scale(offset.dot(axis)));
    let radial_dist_m = perp.norm();
    let lateral_offset_m = (perp.x * perp.x + perp.y * perp.y).sqrt();
    let vertical_offset_m = follower_pos.z - center.z;
    let cone_radius_m =
        0.5 * leader.rotor_span_m + clamped_axial * config.cone_half_angle_rad.tan();
    let in_wake_cone = axial_dist_m > 0.0
        && axial_dist_m <= config.max_wake_length_m
        && radial_dist_m <= cone_radius_m;
    Ok(WakeGeometry {
        axial_dist_m,
        radial_dist_m,
        lateral_offset_m,
        vertical_offset_m,
        cone_radius_m,
        in_wake_cone,
    })
}

fn vortex_core_radius_m(span_m: f64, axial_dist_m: f64, config: &WakeConfig) -> f64 {
    (span_m * config.core_radius_ratio).max(0.1) + 0.02 * axial_dist_m.max(0.0)
}

fn decayed_circulation_m2s(circulation_m2s: f64, axial_dist_m: f64, config: &WakeConfig) -> f64 {
    circulation_m2s * (-axial_dist_m / config.decay_distance_m).exp()
}

/// Computes Burnham-Hallock induced tangential velocity (m/s) with axial decay.
pub fn induced_tangential_velocity_mps(
    circulation_m2s: f64,
    span_m: f64,
    axial_dist_m: f64,
    radial_dist_m: f64,
    config: &WakeConfig,
) -> Result<f64, WakeError> {
    config.validate()?;
    if !circulation_m2s.is_finite()
        || !span_m.is_finite()
        || !axial_dist_m.is_finite()
        || !radial_dist_m.is_finite()
    {
        return Err(WakeError::NonFiniteInput);
    }
    if circulation_m2s < 0.0 || span_m <= 0.0 || radial_dist_m < 0.0 {
        return Err(WakeError::InvalidGeometry(
            "invalid vortex velocity query parameter",
        ));
    }
    if axial_dist_m <= 0.0 || axial_dist_m > config.max_wake_length_m {
        return Ok(0.0);
    }
    let gamma = decayed_circulation_m2s(circulation_m2s, axial_dist_m, config);
    let r_c = vortex_core_radius_m(span_m, axial_dist_m, config);
    let denom = radial_dist_m * radial_dist_m + r_c * r_c;
    Ok((gamma / (2.0 * std::f64::consts::PI)) * (radial_dist_m / denom))
}

/// Classifies encounter severity from induced velocity and cone membership.
pub fn classify_wake_severity(
    velocity_mps: f64,
    in_wake_cone: bool,
    config: &WakeConfig,
) -> Result<WakeSeverity, WakeError> {
    if !velocity_mps.is_finite() {
        return Err(WakeError::NonFiniteInput);
    }
    Ok(if velocity_mps >= config.severe_velocity_mps {
        WakeSeverity::Severe
    } else if velocity_mps >= config.hazard_velocity_mps {
        WakeSeverity::Hazardous
    } else if velocity_mps >= config.caution_velocity_mps || in_wake_cone {
        WakeSeverity::Caution
    } else {
        WakeSeverity::Clear
    })
}

/// Evaluates wake risk and recommends safe lateral or vertical separation.
pub fn advise_wake_separation(
    leader: &WakeLeader,
    follower_pos: Vec3,
    config: &WakeConfig,
) -> Result<SeparationAdvisory, WakeError> {
    let g = compute_wake_geometry(leader, follower_pos, config)?;
    let v_tan = induced_tangential_velocity_mps(
        leader.circulation_m2s,
        leader.rotor_span_m,
        g.axial_dist_m,
        g.radial_dist_m,
        config,
    )?;
    let r_c = vortex_core_radius_m(leader.rotor_span_m, g.axial_dist_m, config);
    let core_peak = decayed_circulation_m2s(leader.circulation_m2s, g.axial_dist_m, config)
        / (4.0 * std::f64::consts::PI * r_c);
    let v_eff = if g.in_wake_cone {
        v_tan.max(core_peak)
    } else {
        v_tan
    };
    let severity = classify_wake_severity(v_eff, g.in_wake_cone, config)?;
    let safe_lat = g.cone_radius_m + config.lateral_margin_m;
    let safe_vert = g.cone_radius_m + config.vertical_margin_m;
    let active = severity != WakeSeverity::Clear;
    let (axis, _) = wake_axis_and_horiz(leader.velocity_mps);
    let vertical_axis = axis.z.abs() >= std::f64::consts::FRAC_1_SQRT_2;
    Ok(SeparationAdvisory {
        severity,
        in_wake_cone: g.in_wake_cone,
        axial_dist_m: g.axial_dist_m,
        radial_dist_m: g.radial_dist_m,
        cone_radius_m: g.cone_radius_m,
        induced_velocity_mps: v_eff,
        safe_lateral_sep_m: safe_lat,
        safe_vertical_sep_m: safe_vert,
        recommended_lateral_shift_m: if active {
            (safe_lat - g.lateral_offset_m).max(0.0)
        } else {
            0.0
        },
        recommended_climb_m: if active && !vertical_axis {
            (safe_vert - g.vertical_offset_m).max(0.0)
        } else {
            0.0
        },
    })
}

/// Evaluates wake separation advisories for a slice of trailing follower positions.
pub fn evaluate_swarm_wake_guard(
    leader: &WakeLeader,
    followers: &[Vec3],
    config: &WakeConfig,
) -> Result<Vec<SeparationAdvisory>, WakeError> {
    config.validate()?;
    leader.validate()?;
    followers
        .iter()
        .map(|&pos| advise_wake_separation(leader, pos, config))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_leader() -> WakeLeader {
        WakeLeader {
            position_m: Vec3::new(0.0, 0.0, 50.0),
            velocity_mps: Vec3::new(15.0, 0.0, 0.0),
            rotor_span_m: 1.6,
            circulation_m2s: 12.0,
        }
    }

    #[test]
    fn config_validation_rejects_bad_thresholds() {
        let mut cfg = WakeConfig::default();
        assert!(cfg.validate().is_ok());
        cfg.hazard_velocity_mps = cfg.caution_velocity_mps;
        assert!(matches!(cfg.validate(), Err(WakeError::InvalidConfig(_))));
        cfg.hazard_velocity_mps = f64::NAN;
        assert!(matches!(cfg.validate(), Err(WakeError::InvalidConfig(_))));
    }

    #[test]
    fn circulation_scales_with_weight_and_clamps_hover_speed() {
        let g_fast = estimate_circulation_m2s(8.0, 16.0, 1.6, 1.225).unwrap();
        let g_slow = estimate_circulation_m2s(8.0, 0.0, 1.6, 1.225).unwrap();
        assert!(g_slow > g_fast && g_fast > 0.0);
        assert!(matches!(
            estimate_circulation_m2s(-1.0, 10.0, 1.6, 1.225),
            Err(WakeError::InvalidGeometry(_))
        ));
        assert_eq!(
            estimate_circulation_m2s(8.0, f64::INFINITY, 1.6, 1.225),
            Err(WakeError::NonFiniteInput)
        );
    }

    #[test]
    fn wake_cone_geometry_tracks_trailing_and_hover_wash() {
        let cfg = WakeConfig::default();
        let leader = sample_leader();
        let trail = compute_wake_geometry(&leader, Vec3::new(-20.0, 0.0, 48.8), &cfg).unwrap();
        assert!(trail.in_wake_cone && (trail.axial_dist_m - 20.0).abs() < 1e-9);
        let ahead = compute_wake_geometry(&leader, Vec3::new(10.0, 0.0, 50.0), &cfg).unwrap();
        assert!(!ahead.in_wake_cone && ahead.axial_dist_m < 0.0);
        let hover = WakeLeader {
            velocity_mps: Vec3::default(),
            ..leader
        };
        let below = compute_wake_geometry(&hover, Vec3::new(0.0, 0.2, 42.0), &cfg).unwrap();
        assert!(below.in_wake_cone && (below.axial_dist_m - 8.0).abs() < 1e-9);
    }

    #[test]
    fn burnham_hallock_velocity_peaks_at_core_and_decays_axially() {
        let cfg = WakeConfig::default();
        let v_center = induced_tangential_velocity_mps(12.0, 1.6, 15.0, 0.0, &cfg).unwrap();
        let r_c = vortex_core_radius_m(1.6, 15.0, &cfg);
        let v_core = induced_tangential_velocity_mps(12.0, 1.6, 15.0, r_c, &cfg).unwrap();
        let v_far = induced_tangential_velocity_mps(12.0, 1.6, 15.0, 12.0, &cfg).unwrap();
        let v_aft = induced_tangential_velocity_mps(12.0, 1.6, 60.0, r_c, &cfg).unwrap();
        assert!(v_center == 0.0 && v_core > v_far && v_core > v_aft);
    }

    #[test]
    fn separation_advisory_and_batch_guard_recommend_clear_offsets() {
        let cfg = WakeConfig::default();
        let leader = WakeLeader {
            circulation_m2s: 25.0,
            ..sample_leader()
        };
        let inside = Vec3::new(-15.0, 0.0, 49.1);
        let clear = Vec3::new(-15.0, 15.0, 50.0);
        let ahead = Vec3::new(15.0, 0.0, 50.0);
        let batch = evaluate_swarm_wake_guard(&leader, &[inside, clear, ahead], &cfg).unwrap();
        assert_eq!(batch.len(), 3);
        assert!(batch[0].in_wake_cone && batch[0].severity >= WakeSeverity::Caution);
        assert!(batch[0].recommended_lateral_shift_m > 0.0 && batch[0].recommended_climb_m > 0.0);
        assert_eq!(batch[1].severity, WakeSeverity::Clear);
        assert_eq!(batch[1].recommended_lateral_shift_m, 0.0);
        assert_eq!(batch[2].severity, WakeSeverity::Clear);
        assert_eq!(
            advise_wake_separation(&leader, Vec3::new(f64::NAN, 0.0, 50.0), &cfg),
            Err(WakeError::NonFiniteInput)
        );
    }

    #[test]
    fn estimate_circulation_uses_elliptic_pi_over_4_vortex_spacing() {
        let gamma = estimate_circulation_m2s(8.0, 16.0, 1.6, 1.225).unwrap();
        let expected = (8.0 * GRAVITY_MPS2) / (1.225 * 16.0 * (std::f64::consts::PI / 4.0) * 1.6);
        assert!((gamma - expected).abs() < 1e-6);
        assert!((gamma - 3.185_262).abs() < 1e-5);

        let cfg = WakeConfig::default();
        let gamma_8mps = estimate_circulation_m2s(8.0, 8.0, 1.6, 1.225).unwrap();
        let leader = WakeLeader {
            position_m: Vec3::new(0.0, 0.0, 50.0),
            velocity_mps: Vec3::new(8.0, 0.0, 0.0),
            rotor_span_m: 1.6,
            circulation_m2s: gamma_8mps,
        };
        let adv = advise_wake_separation(&leader, Vec3::new(-1.0, 0.3, 49.94), &cfg).unwrap();
        assert_eq!(adv.severity, WakeSeverity::Hazardous);
    }

    #[test]
    fn hover_noise_and_slow_descent_keep_downward_wash_cone() {
        let cfg = WakeConfig::default();
        let follower = Vec3::new(0.0, 0.2, 42.0);
        let gamma = estimate_circulation_m2s(8.0, 0.0, 1.6, 1.225).unwrap();
        let baseline = advise_wake_separation(
            &WakeLeader {
                position_m: Vec3::new(0.0, 0.0, 50.0),
                velocity_mps: Vec3::default(),
                rotor_span_m: 1.6,
                circulation_m2s: gamma,
            },
            follower,
            &cfg,
        )
        .unwrap();
        assert!(baseline.in_wake_cone && baseline.severity >= WakeSeverity::Hazardous);
        let velocities = [
            Vec3::new(0.0011, 0.0, 0.0),
            Vec3::new(0.05, 0.0, 0.0),
            Vec3::new(0.2, 0.0, 0.0),
            Vec3::new(0.0, 0.0, -0.5),
        ];
        for vel in velocities {
            let leader = WakeLeader {
                position_m: Vec3::new(0.0, 0.0, 50.0),
                velocity_mps: vel,
                rotor_span_m: 1.6,
                circulation_m2s: estimate_circulation_m2s(8.0, vel.norm(), 1.6, 1.225).unwrap(),
            };
            let adv = advise_wake_separation(&leader, follower, &cfg).unwrap();
            assert!(
                adv.in_wake_cone,
                "expected follower in cone for vel {vel:?}"
            );
            assert_eq!(adv.severity, baseline.severity);
            assert!(adv.recommended_lateral_shift_m > 0.0 && adv.recommended_climb_m == 0.0);
        }
    }

    #[test]
    fn vertical_wake_advisory_does_not_recommend_climbing_into_stronger_wash() {
        let cfg = WakeConfig::default();
        let follower = Vec3::new(0.0, 0.2, 42.0);
        for (speed, vel) in [(0.0, Vec3::default()), (3.0, Vec3::new(0.0, 0.0, 3.0))] {
            let leader = WakeLeader {
                position_m: Vec3::new(0.0, 0.0, 50.0),
                velocity_mps: vel,
                rotor_span_m: 1.6,
                circulation_m2s: estimate_circulation_m2s(8.0, speed, 1.6, 1.225).unwrap(),
            };
            let adv = advise_wake_separation(&leader, follower, &cfg).unwrap();
            assert_eq!(adv.recommended_climb_m, 0.0);
            assert!(adv.recommended_lateral_shift_m > 0.0);
            let climbed = Vec3::new(follower.x, follower.y, follower.z + adv.recommended_climb_m);
            let after_climb = advise_wake_separation(&leader, climbed, &cfg).unwrap();
            assert!(after_climb.severity <= adv.severity);
            let shifted = Vec3::new(
                follower.x,
                follower.y + adv.recommended_lateral_shift_m,
                follower.z,
            );
            let after_shift = advise_wake_separation(&leader, shifted, &cfg).unwrap();
            assert_eq!(after_shift.severity, WakeSeverity::Clear);
        }
    }

    #[test]
    fn classify_wake_severity_rejects_non_finite_velocity() {
        let cfg = WakeConfig::default();
        assert_eq!(
            classify_wake_severity(f64::NAN, false, &cfg),
            Err(WakeError::NonFiniteInput)
        );
        assert_eq!(
            classify_wake_severity(cfg.severe_velocity_mps, false, &cfg),
            Ok(WakeSeverity::Severe)
        );
        assert_eq!(
            classify_wake_severity(0.1, true, &cfg),
            Ok(WakeSeverity::Caution)
        );
    }
}
