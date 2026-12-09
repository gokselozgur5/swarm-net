//! Feedforward wind gust rejection and attitude tilt compensation observer.

use crate::vec3::Vec3;

/// Errors returned by wind gust observer and tilt compensation operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WindGustError {
    NonFiniteInput,
    InvalidConfig(&'static str),
    InvalidDt,
}

/// Physical parameters, observer cutoffs, and limits for wind gust rejection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindRejectorConfig {
    pub mass_kg: f64,
    pub drag_coeff_n_per_mps: f64,
    pub gravity_mps2: f64,
    pub observer_cutoff_hz: f64,
    pub baseline_cutoff_hz: f64,
    pub airspeed_blend_gain: f64,
    pub feedforward_gain: f64,
    pub gust_threshold_mps: f64,
    pub gust_accel_threshold_mps2: f64,
    pub max_ff_accel_mps2: f64,
    pub max_tilt_rad: f64,
    pub max_tilt_rate_rad_s: f64,
}

impl Default for WindRejectorConfig {
    fn default() -> Self {
        Self {
            mass_kg: 2.0,
            drag_coeff_n_per_mps: 0.45,
            gravity_mps2: 9.80665,
            observer_cutoff_hz: 2.5,
            baseline_cutoff_hz: 0.15,
            airspeed_blend_gain: 0.65,
            feedforward_gain: 0.85,
            gust_threshold_mps: 2.5,
            gust_accel_threshold_mps2: 1.5,
            max_ff_accel_mps2: 6.0,
            max_tilt_rad: 0.45,
            max_tilt_rate_rad_s: 2.5,
        }
    }
}

fn ensure_finite_vec3(v: Vec3) -> Result<(), WindGustError> {
    if !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite() {
        return Err(WindGustError::NonFiniteInput);
    }
    Ok(())
}

impl WindRejectorConfig {
    /// Validates physical constants, observer gains, and actuation limits.
    pub fn validate(&self) -> Result<(), WindGustError> {
        let vals = [
            self.mass_kg,
            self.drag_coeff_n_per_mps,
            self.gravity_mps2,
            self.observer_cutoff_hz,
            self.baseline_cutoff_hz,
            self.airspeed_blend_gain,
            self.feedforward_gain,
            self.gust_threshold_mps,
            self.gust_accel_threshold_mps2,
            self.max_ff_accel_mps2,
            self.max_tilt_rad,
            self.max_tilt_rate_rad_s,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(WindGustError::NonFiniteInput);
        }
        if self.mass_kg <= 0.0 || self.gravity_mps2 <= 0.0 || self.drag_coeff_n_per_mps < 0.0 {
            return Err(WindGustError::InvalidConfig(
                "invalid mass, gravity, or drag",
            ));
        }
        if self.observer_cutoff_hz <= 0.0 || self.baseline_cutoff_hz <= 0.0 {
            return Err(WindGustError::InvalidConfig(
                "cutoff frequencies must be > 0",
            ));
        }
        if !(0.0..=1.0).contains(&self.airspeed_blend_gain) || self.feedforward_gain < 0.0 {
            return Err(WindGustError::InvalidConfig(
                "invalid observer or feedforward gain",
            ));
        }
        if self.gust_threshold_mps <= 0.0 || self.gust_accel_threshold_mps2 <= 0.0 {
            return Err(WindGustError::InvalidConfig("gust thresholds must be > 0"));
        }
        if self.max_ff_accel_mps2 <= 0.0
            || self.max_tilt_rad <= 0.0
            || self.max_tilt_rate_rad_s <= 0.0
        {
            return Err(WindGustError::InvalidConfig("actuation limits must be > 0"));
        }
        Ok(())
    }
}

/// Instantaneous sensor and command snapshot in ENU frame for gust estimation.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct WindMeasurement {
    pub ground_vel_enu_mps: Vec3,
    pub airspeed_enu_mps: Option<Vec3>,
    pub imu_accel_enu_mps2: Vec3,
    pub nominal_thrust_accel_enu_mps2: Vec3,
    pub yaw_rad: f64,
}

impl WindMeasurement {
    /// Validates that all kinematic, IMU, and attitude inputs are finite.
    pub fn validate(&self) -> Result<(), WindGustError> {
        ensure_finite_vec3(self.ground_vel_enu_mps)?;
        if let Some(air) = self.airspeed_enu_mps {
            ensure_finite_vec3(air)?;
        }
        ensure_finite_vec3(self.imu_accel_enu_mps2)?;
        ensure_finite_vec3(self.nominal_thrust_accel_enu_mps2)?;
        if !self.yaw_rad.is_finite() {
            return Err(WindGustError::NonFiniteInput);
        }
        Ok(())
    }
}

/// Estimated disturbance state and feedforward attitude compensation output.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GustRejectionOutput {
    pub estimated_wind_enu_mps: Vec3,
    pub wind_baseline_enu_mps: Vec3,
    pub gust_delta_enu_mps: Vec3,
    pub disturbance_accel_enu_mps2: Vec3,
    pub feedforward_accel_enu_mps2: Vec3,
    pub roll_comp_rad: f64,
    pub pitch_comp_rad: f64,
    pub gust_detected: bool,
}

fn lpf_alpha(cutoff_hz: f64, dt_s: f64) -> f64 {
    1.0 - (-std::f64::consts::TAU * cutoff_hz * dt_s).exp()
}

fn blend_vec3(current: Vec3, target: Vec3, alpha: f64) -> Vec3 {
    current.add(target.sub(current).scale(alpha))
}

fn slew_limit(prev: f64, target: f64, max_rate: f64, dt_s: f64) -> f64 {
    let max_step = max_rate * dt_s;
    let delta = (target - prev).clamp(-max_step, max_step);
    prev + delta
}

/// Converts horizontal ENU feedforward acceleration into body `(roll_rad, pitch_rad)` tilt offsets.
/// Uses FLU convention (`+pitch` noses `+X` up, `+roll` drops right wing `-Y`).
pub fn accel_enu_to_tilt_rad(
    accel_enu: Vec3,
    yaw_rad: f64,
    gravity_mps2: f64,
    max_tilt_rad: f64,
) -> (f64, f64) {
    let (sy, cy) = yaw_rad.sin_cos();
    let a_fwd = accel_enu.x * cy + accel_enu.y * sy;
    let a_left = -accel_enu.x * sy + accel_enu.y * cy;
    let g = gravity_mps2.max(1e-6);
    let roll = -a_left.atan2(g);
    let pitch = -a_fwd.atan2(g);
    let limit = max_tilt_rad.max(0.0);
    let mag = roll.hypot(pitch);
    if mag > limit && mag > 0.0 {
        let scale = limit / mag;
        (roll * scale, pitch * scale)
    } else {
        (roll, pitch)
    }
}

/// Disturbance-observer wind gust rejector and attitude tilt compensator.
#[derive(Debug, Clone, PartialEq)]
pub struct WindGustRejector {
    config: WindRejectorConfig,
    estimated_wind_enu: Vec3,
    wind_baseline_enu: Vec3,
    disturbance_accel_enu: Vec3,
    roll_comp_rad: f64,
    pitch_comp_rad: f64,
    initialized: bool,
}

impl WindGustRejector {
    /// Creates a new wind gust rejector after validating configuration.
    pub fn new(config: WindRejectorConfig) -> Result<Self, WindGustError> {
        config.validate()?;
        Ok(Self {
            config,
            estimated_wind_enu: Vec3::default(),
            wind_baseline_enu: Vec3::default(),
            disturbance_accel_enu: Vec3::default(),
            roll_comp_rad: 0.0,
            pitch_comp_rad: 0.0,
            initialized: false,
        })
    }

    /// Resets observer filters and attitude tilt compensation state to zero.
    pub fn reset(&mut self) {
        self.estimated_wind_enu = Vec3::default();
        self.wind_baseline_enu = Vec3::default();
        self.disturbance_accel_enu = Vec3::default();
        self.roll_comp_rad = 0.0;
        self.pitch_comp_rad = 0.0;
        self.initialized = false;
    }

    /// Returns the active rejector configuration.
    pub fn config(&self) -> &WindRejectorConfig {
        &self.config
    }

    /// Returns the current estimated ENU wind velocity (m/s).
    pub fn estimated_wind_enu(&self) -> Vec3 {
        self.estimated_wind_enu
    }

    /// Returns the current filtered ENU disturbance acceleration (m/s^2).
    pub fn disturbance_accel_enu(&self) -> Vec3 {
        self.disturbance_accel_enu
    }

    /// Returns the current slew-limited `(roll_comp_rad, pitch_comp_rad)` offsets.
    pub fn tilt_offsets_rad(&self) -> (f64, f64) {
        (self.roll_comp_rad, self.pitch_comp_rad)
    }
}

impl WindGustRejector {
    fn update_observer(&mut self, meas: &WindMeasurement, dt_s: f64) {
        let alpha_obs = lpf_alpha(self.config.observer_cutoff_hz, dt_s);
        let alpha_base = lpf_alpha(self.config.baseline_cutoff_hz, dt_s);
        let k_drag_over_m = self.config.drag_coeff_n_per_mps / self.config.mass_kg;

        let raw_imu_dist = meas
            .imu_accel_enu_mps2
            .sub(meas.nominal_thrust_accel_enu_mps2);
        let w_dob = if k_drag_over_m > 1e-9 {
            meas.ground_vel_enu_mps
                .add(raw_imu_dist.scale(1.0 / k_drag_over_m))
        } else {
            Vec3::default()
        };

        let w_fused = match meas.airspeed_enu_mps {
            Some(air) => {
                let w_kin = meas.ground_vel_enu_mps.sub(air);
                if k_drag_over_m > 1e-9 {
                    blend_vec3(w_dob, w_kin, self.config.airspeed_blend_gain)
                } else {
                    w_kin
                }
            }
            None => w_dob,
        };

        if !self.initialized {
            self.estimated_wind_enu = w_fused;
            self.wind_baseline_enu = w_fused;
            self.disturbance_accel_enu = raw_imu_dist;
            self.initialized = true;
            return;
        }

        self.estimated_wind_enu = blend_vec3(self.estimated_wind_enu, w_fused, alpha_obs);
        self.wind_baseline_enu =
            blend_vec3(self.wind_baseline_enu, self.estimated_wind_enu, alpha_base);
        let gust_drag = self
            .estimated_wind_enu
            .sub(self.wind_baseline_enu)
            .scale(k_drag_over_m);
        let dist_target = if raw_imu_dist.norm() > 1e-6 {
            raw_imu_dist
        } else {
            gust_drag
        };
        self.disturbance_accel_enu = blend_vec3(self.disturbance_accel_enu, dist_target, alpha_obs);
    }
}

impl WindGustRejector {
    /// Advances the wind observer by `dt_s` and computes slew-limited tilt compensation.
    pub fn step(
        &mut self,
        meas: &WindMeasurement,
        dt_s: f64,
    ) -> Result<GustRejectionOutput, WindGustError> {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return Err(WindGustError::InvalidDt);
        }
        meas.validate()?;
        self.update_observer(meas, dt_s);

        let gust_delta = self.estimated_wind_enu.sub(self.wind_baseline_enu);
        let gust_detected = gust_delta.norm() >= self.config.gust_threshold_mps
            || self.disturbance_accel_enu.norm() >= self.config.gust_accel_threshold_mps2;

        let horiz_dist = Vec3::new(
            self.disturbance_accel_enu.x,
            self.disturbance_accel_enu.y,
            0.0,
        );
        let ff_accel = horiz_dist
            .scale(-self.config.feedforward_gain)
            .clamp_norm(self.config.max_ff_accel_mps2);

        let (target_roll, target_pitch) = accel_enu_to_tilt_rad(
            ff_accel,
            meas.yaw_rad,
            self.config.gravity_mps2,
            self.config.max_tilt_rad,
        );
        self.roll_comp_rad = slew_limit(
            self.roll_comp_rad,
            target_roll,
            self.config.max_tilt_rate_rad_s,
            dt_s,
        );
        self.pitch_comp_rad = slew_limit(
            self.pitch_comp_rad,
            target_pitch,
            self.config.max_tilt_rate_rad_s,
            dt_s,
        );

        Ok(GustRejectionOutput {
            estimated_wind_enu_mps: self.estimated_wind_enu,
            wind_baseline_enu_mps: self.wind_baseline_enu,
            gust_delta_enu_mps: gust_delta,
            disturbance_accel_enu_mps2: self.disturbance_accel_enu,
            feedforward_accel_enu_mps2: ff_accel,
            roll_comp_rad: self.roll_comp_rad,
            pitch_comp_rad: self.pitch_comp_rad,
            gust_detected,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validation_rejects_invalid_config_dt_and_non_finite_inputs() {
        let bad_cfg = WindRejectorConfig {
            mass_kg: 0.0,
            ..Default::default()
        };
        assert_eq!(
            WindGustRejector::new(bad_cfg),
            Err(WindGustError::InvalidConfig(
                "invalid mass, gravity, or drag"
            ))
        );
        let mut rej = WindGustRejector::new(WindRejectorConfig::default()).unwrap();
        let meas = WindMeasurement::default();
        assert_eq!(rej.step(&meas, 0.0), Err(WindGustError::InvalidDt));
        assert_eq!(rej.step(&meas, f64::NAN), Err(WindGustError::InvalidDt));
        let nan_meas = WindMeasurement {
            yaw_rad: f64::INFINITY,
            ..meas
        };
        assert_eq!(
            rej.step(&nan_meas, 0.02),
            Err(WindGustError::NonFiniteInput)
        );
    }

    #[test]
    fn enu_accel_to_tilt_rotates_with_yaw_and_clamps() {
        let (r0, p0) = accel_enu_to_tilt_rad(Vec3::new(2.0, 0.0, 0.0), 0.0, 9.80665, 0.45);
        assert!(r0.abs() < 1e-12 && p0 < -0.15);
        let (r90, p90) = accel_enu_to_tilt_rad(
            Vec3::new(2.0, 0.0, 0.0),
            std::f64::consts::FRAC_PI_2,
            9.80665,
            0.45,
        );
        assert!(r90 > 0.15 && p90.abs() < 1e-12);
        let (_, p_clamp) = accel_enu_to_tilt_rad(Vec3::new(50.0, 0.0, 0.0), 0.0, 9.80665, 0.3);
        assert!((p_clamp + 0.3).abs() < 1e-12);
    }

    #[test]
    fn diagonal_accel_clamps_combined_tilt_magnitude() {
        let max_tilt = 0.45;
        let (roll, pitch) = accel_enu_to_tilt_rad(Vec3::new(6.0, 6.0, 0.0), 0.0, 9.80665, max_tilt);
        assert!(roll.hypot(pitch) <= max_tilt + 1e-12);
        let combined = (roll.cos() * pitch.cos()).acos();
        assert!(combined <= max_tilt + 1e-12);
        assert!((roll - pitch).abs() < 1e-12);
        assert!((roll + max_tilt / std::f64::consts::SQRT_2).abs() < 1e-9);

        let mut rej = WindGustRejector::new(WindRejectorConfig::default()).unwrap();
        let meas = WindMeasurement {
            imu_accel_enu_mps2: Vec3::new(8.0, 8.0, 0.0),
            ..Default::default()
        };
        let mut out = GustRejectionOutput::default();
        for _ in 0..500 {
            out = rej.step(&meas, 0.02).unwrap();
        }
        assert!(out.roll_comp_rad.hypot(out.pitch_comp_rad) <= max_tilt + 1e-12);
        let step_combined = (out.roll_comp_rad.cos() * out.pitch_comp_rad.cos()).acos();
        assert!(step_combined <= max_tilt + 1e-12);
    }

    #[test]
    fn dob_and_airspeed_converge_to_gust_and_tilt_into_wind() {
        let cfg = WindRejectorConfig::default();
        let mut rej = WindGustRejector::new(cfg).unwrap();
        let calm = WindMeasurement::default();
        for _ in 0..20 {
            rej.step(&calm, 0.02).unwrap();
        }
        let gust_drag = 6.0 * (cfg.drag_coeff_n_per_mps / cfg.mass_kg);
        let gust_meas = WindMeasurement {
            airspeed_enu_mps: Some(Vec3::new(-6.0, 0.0, 0.0)),
            imu_accel_enu_mps2: Vec3::new(gust_drag, 0.0, 0.0),
            ..Default::default()
        };
        let mut peak_gust = false;
        let mut out = GustRejectionOutput::default();
        for i in 0..60 {
            out = rej.step(&gust_meas, 0.02).unwrap();
            if i == 15 {
                peak_gust = out.gust_detected;
            }
        }
        assert!(peak_gust);
        assert!((out.estimated_wind_enu_mps.x - 6.0).abs() < 0.35);
        assert!(out.feedforward_accel_enu_mps2.x < -1.0);
        assert!(out.pitch_comp_rad > 0.08 && out.roll_comp_rad.abs() < 1e-9);
    }

    #[test]
    fn slew_rate_limits_tilt_step_and_reset_clears_state() {
        let cfg = WindRejectorConfig {
            max_tilt_rate_rad_s: 1.0,
            observer_cutoff_hz: 20.0,
            ..Default::default()
        };
        let mut rej = WindGustRejector::new(cfg).unwrap();
        let big_gust = WindMeasurement {
            imu_accel_enu_mps2: Vec3::new(8.0, 0.0, 0.0),
            ..Default::default()
        };
        let out = rej.step(&big_gust, 0.02).unwrap();
        assert!(out.pitch_comp_rad <= 0.02 + 1e-9 && out.pitch_comp_rad > 0.0);
        rej.reset();
        assert_eq!(rej.estimated_wind_enu(), Vec3::default());
        assert_eq!(rej.disturbance_accel_enu(), Vec3::default());
        assert_eq!(rej.tilt_offsets_rad(), (0.0, 0.0));
    }

    #[test]
    fn steady_wind_adapts_baseline_and_clears_gust_flag() {
        let mut rej = WindGustRejector::new(WindRejectorConfig::default()).unwrap();
        let steady = WindMeasurement {
            airspeed_enu_mps: Some(Vec3::new(0.0, -5.0, 0.0)),
            ..Default::default()
        };
        let mut out = GustRejectionOutput::default();
        for _ in 0..250 {
            out = rej.step(&steady, 0.02).unwrap();
        }
        assert!(!out.gust_detected);
        assert!((out.wind_baseline_enu_mps.y - out.estimated_wind_enu_mps.y).abs() < 0.2);
    }

    #[test]
    fn airspeed_only_gust_triggers_roll_compensation_with_north_yaw() {
        let cfg = WindRejectorConfig {
            airspeed_blend_gain: 1.0,
            ..Default::default()
        };
        let mut rej = WindGustRejector::new(cfg).unwrap();
        let calm = WindMeasurement {
            yaw_rad: std::f64::consts::FRAC_PI_2,
            ..Default::default()
        };
        for _ in 0..10 {
            rej.step(&calm, 0.02).unwrap();
        }
        let east_gust = WindMeasurement {
            airspeed_enu_mps: Some(Vec3::new(-8.0, 0.0, 0.0)),
            yaw_rad: std::f64::consts::FRAC_PI_2,
            ..Default::default()
        };
        let mut out = GustRejectionOutput::default();
        for _ in 0..25 {
            out = rej.step(&east_gust, 0.02).unwrap();
        }
        assert!(out.gust_detected);
        assert!(out.roll_comp_rad < -0.05 && out.pitch_comp_rad.abs() < 1e-9);
    }
}
