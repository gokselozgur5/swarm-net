//! Ballistic parachute and emergency descent footprint predictor.
use crate::poly_fence::{FenceMode, Point2D, PolygonFence};
use crate::vec3::Vec3;

/// Errors returned by parabolic landing validation and prediction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LandingError {
    NonFiniteInput,
    InvalidConfig(&'static str),
    NonPositiveAltitude,
    InvalidSafeZone,
}

/// Physical and uncertainty parameters for emergency parachute descent.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParachuteConfig {
    pub gravity_mps2: f64,
    pub deploy_delay_s: f64,
    pub canopy_sink_rate_mps: f64,
    pub ballistic_tau_s: f64,
    pub wind_sigma_along_mps: f64,
    pub wind_sigma_cross_mps: f64,
    pub deploy_sigma_s: f64,
    pub position_sigma_m: f64,
}

/// Aircraft release state and mean ambient wind in local ENU meters and m/s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReleaseState {
    pub position: Vec3,
    pub velocity: Vec3,
    pub wind_xy: [f64; 2],
}

/// 2-sigma horizontal landing dispersion ellipse in local ENU meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DispersionEllipse {
    pub center_xy: [f64; 2],
    pub semi_major_m: f64,
    pub semi_minor_m: f64,
    pub orientation_rad: f64,
}

/// Predicted emergency descent duration, impact speed, and 2-sigma footprint.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingFootprint {
    pub descent_time_s: f64,
    pub impact_vertical_speed_mps: f64,
    pub ground_hit_during_deploy: bool,
    pub ellipse: DispersionEllipse,
}

impl Default for ParachuteConfig {
    fn default() -> Self {
        Self {
            gravity_mps2: 9.80665,
            deploy_delay_s: 1.2,
            canopy_sink_rate_mps: 4.5,
            ballistic_tau_s: 1.5,
            wind_sigma_along_mps: 1.2,
            wind_sigma_cross_mps: 0.8,
            deploy_sigma_s: 0.3,
            position_sigma_m: 2.5,
        }
    }
}

impl ParachuteConfig {
    /// Validates physical constants and dispersion parameters.
    pub fn validate(&self) -> Result<(), LandingError> {
        let pos = [
            self.gravity_mps2,
            self.canopy_sink_rate_mps,
            self.ballistic_tau_s,
        ];
        if pos.iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err(LandingError::InvalidConfig(
                "gravity, sink rate, and tau must be positive",
            ));
        }
        let non_neg = [
            self.deploy_delay_s,
            self.wind_sigma_along_mps,
            self.wind_sigma_cross_mps,
            self.deploy_sigma_s,
            self.position_sigma_m,
        ];
        if non_neg.iter().any(|v| !v.is_finite() || *v < 0.0) {
            return Err(LandingError::InvalidConfig(
                "delay and sigma values must be non-negative",
            ));
        }
        Ok(())
    }
}

impl ReleaseState {
    /// Validates finite state coordinates and positive release altitude.
    pub fn validate(&self) -> Result<(), LandingError> {
        let vals = [
            self.position.x,
            self.position.y,
            self.position.z,
            self.velocity.x,
            self.velocity.y,
            self.velocity.z,
            self.wind_xy[0],
            self.wind_xy[1],
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(LandingError::NonFiniteInput);
        }
        if self.position.z <= 0.0 {
            return Err(LandingError::NonPositiveAltitude);
        }
        Ok(())
    }
}

/// Computes `(descent_time_s, impact_vertical_speed_mps, hit_during_deploy)`.
pub fn compute_descent_profile(
    cfg: &ParachuteConfig,
    state: &ReleaseState,
) -> Result<(f64, f64, bool), LandingError> {
    cfg.validate()?;
    state.validate()?;
    let (z0, vz0, g, td) = (
        state.position.z,
        state.velocity.z,
        cfg.gravity_mps2,
        cfg.deploy_delay_s,
    );
    let z_deploy = z0 + vz0 * td - 0.5 * g * td * td;
    if z_deploy <= 0.0 {
        let v_imp = (vz0 * vz0 + 2.0 * g * z0).sqrt();
        return Ok(((vz0 + v_imp) / g, v_imp, true));
    }
    let t_total = td + z_deploy / cfg.canopy_sink_rate_mps;
    Ok((t_total, cfg.canopy_sink_rate_mps, false))
}

/// Predicts mean horizontal landing center `[x, y]` with wind drift and velocity decay.
pub fn predict_landing_center(
    cfg: &ParachuteConfig,
    state: &ReleaseState,
) -> Result<[f64; 2], LandingError> {
    let (t_total, _, _) = compute_descent_profile(cfg, state)?;
    let tau = cfg.ballistic_tau_s;
    let throw_scale = tau * (1.0 - (-t_total / tau).exp());
    let dvx = state.velocity.x - state.wind_xy[0];
    let dvy = state.velocity.y - state.wind_xy[1];
    Ok([
        state.position.x + state.wind_xy[0] * t_total + dvx * throw_scale,
        state.position.y + state.wind_xy[1] * t_total + dvy * throw_scale,
    ])
}

/// Predicts the full emergency descent profile and 2-sigma dispersion ellipse.
pub fn predict_footprint(
    cfg: &ParachuteConfig,
    state: &ReleaseState,
) -> Result<LandingFootprint, LandingError> {
    let (descent_time_s, impact_vertical_speed_mps, ground_hit_during_deploy) =
        compute_descent_profile(cfg, state)?;
    let center_xy = predict_landing_center(cfg, state)?;
    let wind_speed = state.wind_xy[0].hypot(state.wind_xy[1]);
    let pos_var = cfg.position_sigma_m.powi(2);
    let r_along = 2.0
        * (pos_var
            + (cfg.wind_sigma_along_mps * descent_time_s).powi(2)
            + (wind_speed * cfg.deploy_sigma_s).powi(2))
        .sqrt();
    let r_cross = 2.0 * (pos_var + (cfg.wind_sigma_cross_mps * descent_time_s).powi(2)).sqrt();
    let wind_angle = if wind_speed > 1e-9 {
        state.wind_xy[1].atan2(state.wind_xy[0])
    } else {
        0.0
    };
    let (semi_major_m, semi_minor_m, orientation_rad) = if r_along >= r_cross {
        (r_along, r_cross, wind_angle)
    } else {
        (r_cross, r_along, wind_angle + std::f64::consts::FRAC_PI_2)
    };
    Ok(LandingFootprint {
        descent_time_s,
        impact_vertical_speed_mps,
        ground_hit_during_deploy,
        ellipse: DispersionEllipse {
            center_xy,
            semi_major_m,
            semi_minor_m,
            orientation_rad,
        },
    })
}

/// Permissible landing area geometry in local ENU horizontal coordinates.
#[derive(Debug, Clone, PartialEq)]
pub enum SafeZone {
    Circle { center_xy: [f64; 2], radius_m: f64 },
    Polygon(Vec<[f64; 2]>),
}

/// Computes a point on the 2-sigma dispersion ellipse perimeter at parametric angle `theta_rad`.
pub fn ellipse_boundary_point(ellipse: &DispersionEllipse, theta_rad: f64) -> [f64; 2] {
    let (sin_t, cos_t) = theta_rad.sin_cos();
    let (sin_o, cos_o) = ellipse.orientation_rad.sin_cos();
    let (lx, ly) = (ellipse.semi_major_m * cos_t, ellipse.semi_minor_m * sin_t);
    [
        ellipse.center_xy[0] + lx * cos_o - ly * sin_o,
        ellipse.center_xy[1] + lx * sin_o + ly * cos_o,
    ]
}

fn zone_contains(zone: &SafeZone, xy: [f64; 2]) -> Result<bool, LandingError> {
    match zone {
        SafeZone::Circle {
            center_xy,
            radius_m,
        } => {
            if !center_xy[0].is_finite()
                || !center_xy[1].is_finite()
                || !radius_m.is_finite()
                || *radius_m <= 0.0
            {
                return Err(LandingError::InvalidSafeZone);
            }
            Ok((xy[0] - center_xy[0]).hypot(xy[1] - center_xy[1]) <= *radius_m)
        }
        SafeZone::Polygon(verts) => {
            if verts.len() < 3 || verts.iter().any(|v| !v[0].is_finite() || !v[1].is_finite()) {
                return Err(LandingError::InvalidSafeZone);
            }
            let fence = PolygonFence {
                vertices: verts.iter().map(|v| Point2D { x: v[0], y: v[1] }).collect(),
                mode: FenceMode::KeepIn,
                min_alt: 0.0,
                max_alt: 0.0,
            };
            Ok(fence.contains_2d(xy[0], xy[1]))
        }
    }
}

fn polygon_enters_ellipse(ellipse: &DispersionEllipse, verts: &[[f64; 2]]) -> bool {
    let (a, b) = (
        ellipse.semi_major_m.max(1e-9),
        ellipse.semi_minor_m.max(1e-9),
    );
    let (sin_o, cos_o) = ellipse.orientation_rad.sin_cos();
    let to_unit = |p: [f64; 2]| {
        let (dx, dy) = (p[0] - ellipse.center_xy[0], p[1] - ellipse.center_xy[1]);
        [
            (dx * cos_o + dy * sin_o) / a,
            (-dx * sin_o + dy * cos_o) / b,
        ]
    };
    (0..verts.len()).any(|i| {
        let (u0, u1) = (to_unit(verts[i]), to_unit(verts[(i + 1) % verts.len()]));
        let (ex, ey) = (u1[0] - u0[0], u1[1] - u0[1]);
        let len_sq = ex * ex + ey * ey;
        let t = if len_sq > 0.0 {
            (-(u0[0] * ex + u0[1] * ey) / len_sq).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let (px, py) = (u0[0] + t * ex, u0[1] + t * ey);
        px * px + py * py < 1.0 - 1e-12
    })
}

/// Checks whether the full 2-sigma landing footprint stays inside `zone`.
pub fn is_footprint_safe(
    footprint: &LandingFootprint,
    zone: &SafeZone,
) -> Result<bool, LandingError> {
    if !zone_contains(zone, footprint.ellipse.center_xy)? {
        return Ok(false);
    }
    if let SafeZone::Polygon(verts) = zone {
        if polygon_enters_ellipse(&footprint.ellipse, verts) {
            return Ok(false);
        }
    }
    const SAMPLES: usize = 64;
    for k in 0..SAMPLES {
        let theta = 2.0 * std::f64::consts::PI * (k as f64) / (SAMPLES as f64);
        if !zone_contains(zone, ellipse_boundary_point(&footprint.ellipse, theta))? {
            return Ok(false);
        }
    }
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_state(alt_m: f64) -> ReleaseState {
        ReleaseState {
            position: Vec3::new(10.0, -5.0, alt_m),
            velocity: Vec3::default(),
            wind_xy: [4.0, 3.0],
        }
    }

    #[test]
    fn canopy_descent_and_wind_drift_match_analytical() {
        let cfg = ParachuteConfig {
            gravity_mps2: 10.0,
            deploy_delay_s: 1.0,
            canopy_sink_rate_mps: 5.0,
            ballistic_tau_s: 2.0,
            ..ParachuteConfig::default()
        };
        let state = base_state(55.0);
        let (t, v_imp, early) = compute_descent_profile(&cfg, &state).unwrap();
        assert!(!early);
        assert!((t - 11.0).abs() < 1e-9);
        assert!((v_imp - 5.0).abs() < 1e-9);
        let center = predict_landing_center(&cfg, &state).unwrap();
        let throw = 2.0 * (1.0 - (-11.0_f64 / 2.0).exp());
        assert!((center[0] - (10.0 + 4.0 * (11.0 - throw))).abs() < 1e-9);
        assert!((center[1] - (-5.0 + 3.0 * (11.0 - throw))).abs() < 1e-9);
    }

    #[test]
    fn low_altitude_hits_ground_during_deploy_delay() {
        let cfg = ParachuteConfig {
            gravity_mps2: 10.0,
            deploy_delay_s: 2.0,
            ..ParachuteConfig::default()
        };
        let (t, v_imp, early) = compute_descent_profile(&cfg, &base_state(5.0)).unwrap();
        assert!(early);
        assert!((t - 1.0).abs() < 1e-9);
        assert!((v_imp - 10.0).abs() < 1e-9);
    }

    #[test]
    fn ballistic_horizontal_throw_decays_without_wind() {
        let cfg = ParachuteConfig {
            gravity_mps2: 10.0,
            deploy_delay_s: 0.0,
            canopy_sink_rate_mps: 5.0,
            ballistic_tau_s: 2.0,
            ..ParachuteConfig::default()
        };
        let state = ReleaseState {
            position: Vec3::new(0.0, 0.0, 20.0),
            velocity: Vec3::new(10.0, 0.0, 0.0),
            wind_xy: [0.0, 0.0],
        };
        let c = predict_landing_center(&cfg, &state).unwrap();
        assert!((c[0] - 20.0 * (1.0 - (-2.0_f64).exp())).abs() < 1e-9);
        assert!(c[1].abs() < 1e-9);
    }

    #[test]
    fn dispersion_ellipse_aligns_with_wind_and_scales_2sigma() {
        let cfg = ParachuteConfig {
            wind_sigma_along_mps: 2.0,
            wind_sigma_cross_mps: 0.5,
            deploy_sigma_s: 0.0,
            position_sigma_m: 0.0,
            ..ParachuteConfig::default()
        };
        let fp = predict_footprint(&cfg, &base_state(60.0)).unwrap();
        assert!(fp.ellipse.semi_major_m > fp.ellipse.semi_minor_m);
        assert!((fp.ellipse.semi_major_m - 4.0 * fp.descent_time_s).abs() < 1e-9);
        assert!((fp.ellipse.orientation_rad - 3.0_f64.atan2(4.0)).abs() < 1e-9);
        let cross_cfg = ParachuteConfig {
            wind_sigma_along_mps: 0.2,
            wind_sigma_cross_mps: 1.5,
            ..cfg
        };
        let fp2 = predict_footprint(&cross_cfg, &base_state(60.0)).unwrap();
        assert!(
            (fp2.ellipse.orientation_rad - (3.0_f64.atan2(4.0) + std::f64::consts::FRAC_PI_2))
                .abs()
                < 1e-9
        );
    }

    #[test]
    fn safe_zone_checks_circle_and_polygon_conservatively() {
        let fp = predict_footprint(&ParachuteConfig::default(), &base_state(50.0)).unwrap();
        let c = fp.ellipse.center_xy;
        let r = fp.ellipse.semi_major_m;
        assert!(is_footprint_safe(
            &fp,
            &SafeZone::Circle {
                center_xy: c,
                radius_m: r + 1.0
            }
        )
        .unwrap());
        assert!(!is_footprint_safe(
            &fp,
            &SafeZone::Circle {
                center_xy: c,
                radius_m: r - 1.0
            }
        )
        .unwrap());
        let big_box = SafeZone::Polygon(vec![
            [c[0] - 100.0, c[1] - 100.0],
            [c[0] + 100.0, c[1] - 100.0],
            [c[0] + 100.0, c[1] + 100.0],
            [c[0] - 100.0, c[1] + 100.0],
        ]);
        let tight_box = SafeZone::Polygon(vec![
            [c[0] - 1.0, c[1] - 1.0],
            [c[0] + 1.0, c[1] - 1.0],
            [c[0] + 1.0, c[1] + 1.0],
            [c[0] - 1.0, c[1] + 1.0],
        ]);
        assert!(is_footprint_safe(&fp, &big_box).unwrap());
        assert!(!is_footprint_safe(&fp, &tight_box).unwrap());
    }

    #[test]
    fn validation_rejects_invalid_inputs() {
        let cfg = ParachuteConfig::default();
        assert_eq!(
            predict_footprint(&cfg, &base_state(0.0)),
            Err(LandingError::NonPositiveAltitude)
        );
        assert_eq!(
            predict_footprint(
                &ParachuteConfig {
                    canopy_sink_rate_mps: 0.0,
                    ..cfg
                },
                &base_state(20.0)
            ),
            Err(LandingError::InvalidConfig(
                "gravity, sink rate, and tau must be positive"
            ))
        );
        let fp = predict_footprint(&cfg, &base_state(20.0)).unwrap();
        assert_eq!(
            is_footprint_safe(
                &fp,
                &SafeZone::Circle {
                    center_xy: [0.0, 0.0],
                    radius_m: 0.0
                }
            ),
            Err(LandingError::InvalidSafeZone)
        );
        assert_eq!(
            is_footprint_safe(&fp, &SafeZone::Polygon(vec![[0.0, 0.0], [1.0, 0.0]])),
            Err(LandingError::InvalidSafeZone)
        );
    }

    #[test]
    fn non_convex_notch_between_boundary_samples_is_unsafe() {
        let state = ReleaseState {
            position: Vec3::new(0.0, 0.0, 120.0),
            velocity: Vec3::default(),
            wind_xy: [5.0, 0.0],
        };
        let fp = predict_footprint(&ParachuteConfig::default(), &state).unwrap();
        let [cx, cy] = fp.ellipse.center_xy;
        let notched = SafeZone::Polygon(vec![
            [cx - 200.0, cy - 200.0],
            [cx + 1.0, cy - 200.0],
            [cx + 1.0, cy + 15.0],
            [cx + 5.0, cy + 15.0],
            [cx + 5.0, cy - 200.0],
            [cx + 200.0, cy - 200.0],
            [cx + 200.0, cy + 200.0],
            [cx - 200.0, cy + 200.0],
        ]);
        assert!(!is_footprint_safe(&fp, &notched).unwrap());
    }
}
