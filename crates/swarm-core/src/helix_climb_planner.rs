use std::f64::consts::{FRAC_PI_2, TAU};

/// Configuration parameters for 3D helical loiter-climb or loiter-descent planning.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HelixClimbConfig {
    pub radius_m: f64,
    pub airspeed_mps: f64,
    pub max_climb_angle_rad: f64,
}

/// A sampled 3D waypoint along a helical loiter trajectory.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HelixWaypoint {
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub heading_rad: f64,
}

/// Computed 3D helical loiter-climb or loiter-descent trajectory summary.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HelixClimbPlan {
    pub full_turns: u32,
    pub turn_radius_m: f64,
    pub climb_angle_rad: f64,
    pub vertical_pitch_m: f64,
    pub arc_length_m: f64,
}

/// Validation errors for helical climb planning inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HelixClimbError {
    InvalidRadius,
    InvalidAirspeed,
    InvalidMaxClimbAngle,
    InvalidAltitude,
    InvalidStepCount,
}

impl HelixClimbConfig {
    /// Validates that radius, airspeed, and max climb angle are finite and within physical bounds.
    pub fn validate(&self) -> Result<(), HelixClimbError> {
        if !self.radius_m.is_finite() || self.radius_m <= 0.0 {
            return Err(HelixClimbError::InvalidRadius);
        }
        if !self.airspeed_mps.is_finite() || self.airspeed_mps <= 0.0 {
            return Err(HelixClimbError::InvalidAirspeed);
        }
        if !self.max_climb_angle_rad.is_finite()
            || self.max_climb_angle_rad <= 0.0
            || self.max_climb_angle_rad >= FRAC_PI_2
        {
            return Err(HelixClimbError::InvalidMaxClimbAngle);
        }
        Ok(())
    }
}

/// Plans a 3D helical loiter-climb or loiter-descent from `start_z_m` to `target_z_m`.
pub fn plan_helix_climb(
    config: &HelixClimbConfig,
    start_z_m: f64,
    target_z_m: f64,
) -> Result<HelixClimbPlan, HelixClimbError> {
    config.validate()?;
    if !start_z_m.is_finite() || !target_z_m.is_finite() {
        return Err(HelixClimbError::InvalidAltitude);
    }
    let delta_z = target_z_m - start_z_m;
    if delta_z.abs() <= f64::EPSILON {
        return Ok(HelixClimbPlan {
            full_turns: 0,
            turn_radius_m: config.radius_m,
            climb_angle_rad: 0.0,
            vertical_pitch_m: 0.0,
            arc_length_m: 0.0,
        });
    }
    let circumference = TAU * config.radius_m;
    let max_dz_per_turn = circumference * config.max_climb_angle_rad.tan();
    let full_turns = (delta_z.abs() / max_dz_per_turn).ceil().max(1.0) as u32;
    let vertical_pitch_m = delta_z / (full_turns as f64);
    let climb_angle_rad = (vertical_pitch_m / circumference).atan();
    let arc_length_m = (circumference * (full_turns as f64)).hypot(delta_z);
    Ok(HelixClimbPlan {
        full_turns,
        turn_radius_m: config.radius_m,
        climb_angle_rad,
        vertical_pitch_m,
        arc_length_m,
    })
}

/// Samples `steps` 3D waypoints along a planned helix centered at `(center_x_m, center_y_m)`.
pub fn sample_helix_waypoints(
    plan: &HelixClimbPlan,
    center_x_m: f64,
    center_y_m: f64,
    start_z_m: f64,
    steps: usize,
) -> Result<Vec<HelixWaypoint>, HelixClimbError> {
    if steps < 2 {
        return Err(HelixClimbError::InvalidStepCount);
    }
    if !center_x_m.is_finite() || !center_y_m.is_finite() || !start_z_m.is_finite() {
        return Err(HelixClimbError::InvalidAltitude);
    }
    let total_theta = TAU * (plan.full_turns as f64);
    let total_dz = plan.vertical_pitch_m * (plan.full_turns as f64);
    let waypoints = (0..steps)
        .map(|i| {
            let t = (i as f64) / ((steps - 1) as f64);
            let theta = total_theta * t;
            HelixWaypoint {
                x_m: center_x_m + plan.turn_radius_m * theta.cos(),
                y_m: center_y_m + plan.turn_radius_m * theta.sin(),
                z_m: start_z_m + total_dz * t,
                heading_rad: (theta + FRAC_PI_2).rem_euclid(TAU),
            }
        })
        .collect();
    Ok(waypoints)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_cfg() -> HelixClimbConfig {
        HelixClimbConfig {
            radius_m: 50.0,
            airspeed_mps: 20.0,
            max_climb_angle_rad: 0.25,
        }
    }

    #[test]
    fn rejects_invalid_config_and_altitudes() {
        let mut cfg = default_cfg();
        cfg.radius_m = 0.0;
        assert_eq!(
            plan_helix_climb(&cfg, 0.0, 100.0),
            Err(HelixClimbError::InvalidRadius)
        );
        cfg.radius_m = f64::NAN;
        assert_eq!(
            plan_helix_climb(&cfg, 0.0, 100.0),
            Err(HelixClimbError::InvalidRadius)
        );
        cfg = default_cfg();
        cfg.airspeed_mps = -5.0;
        assert_eq!(
            plan_helix_climb(&cfg, 0.0, 100.0),
            Err(HelixClimbError::InvalidAirspeed)
        );
        cfg = default_cfg();
        cfg.max_climb_angle_rad = FRAC_PI_2;
        assert_eq!(
            plan_helix_climb(&cfg, 0.0, 100.0),
            Err(HelixClimbError::InvalidMaxClimbAngle)
        );
        assert_eq!(
            plan_helix_climb(&default_cfg(), f64::INFINITY, 10.0),
            Err(HelixClimbError::InvalidAltitude)
        );
    }

    #[test]
    fn plans_climb_descent_and_zero_delta() {
        let cfg = default_cfg();
        let climb = plan_helix_climb(&cfg, 100.0, 250.0).unwrap();
        assert!(climb.full_turns >= 1);
        assert!(
            climb.climb_angle_rad > 0.0 && climb.climb_angle_rad <= cfg.max_climb_angle_rad + 1e-12
        );
        assert!(climb.arc_length_m > 150.0);

        let descent = plan_helix_climb(&cfg, 250.0, 100.0).unwrap();
        assert_eq!(descent.full_turns, climb.full_turns);
        assert!((descent.vertical_pitch_m + climb.vertical_pitch_m).abs() < 1e-9);
        assert!((descent.arc_length_m - climb.arc_length_m).abs() < 1e-9);

        let flat = plan_helix_climb(&cfg, 100.0, 100.0).unwrap();
        assert_eq!(flat.full_turns, 0);
        assert_eq!(flat.arc_length_m, 0.0);
    }

    #[test]
    fn samples_waypoints_along_helix() {
        let plan = plan_helix_climb(&default_cfg(), 0.0, 120.0).unwrap();
        assert_eq!(
            sample_helix_waypoints(&plan, 0.0, 0.0, 0.0, 1),
            Err(HelixClimbError::InvalidStepCount)
        );
        let wps = sample_helix_waypoints(&plan, 10.0, 20.0, 0.0, 5).unwrap();
        assert_eq!(wps.len(), 5);
        assert!((wps[0].z_m - 0.0).abs() < 1e-9);
        assert!((wps[4].z_m - 120.0).abs() < 1e-9);
    }
}
