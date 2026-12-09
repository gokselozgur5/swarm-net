//! 3D circular loiter orbit vector-field heading and altitude guidance.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OrbitDirection {
    Cw,
    Ccw,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoiterOrbitConfig {
    pub center_x: f64,
    pub center_y: f64,
    pub center_z: f64,
    pub radius: f64,
    pub direction: OrbitDirection,
    pub k_orbit: f64,
    pub k_alt: f64,
    pub max_climb_rate: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoiterOrbitCommand {
    pub heading_rad: f64,
    pub cross_track_error: f64,
    pub vertical_rate: f64,
    pub radial_distance: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoiterOrbitError {
    NonFiniteInput,
    InvalidRadius,
    InvalidGain,
}

pub fn validate_config(cfg: &LoiterOrbitConfig) -> Result<(), LoiterOrbitError> {
    if !cfg.center_x.is_finite()
        || !cfg.center_y.is_finite()
        || !cfg.center_z.is_finite()
        || !cfg.radius.is_finite()
        || !cfg.k_orbit.is_finite()
        || !cfg.k_alt.is_finite()
        || !cfg.max_climb_rate.is_finite()
    {
        return Err(LoiterOrbitError::NonFiniteInput);
    }
    if cfg.radius <= 0.0 {
        return Err(LoiterOrbitError::InvalidRadius);
    }
    if cfg.k_orbit <= 0.0 || cfg.k_alt < 0.0 || cfg.max_climb_rate <= 0.0 {
        return Err(LoiterOrbitError::InvalidGain);
    }
    Ok(())
}

fn normalize_angle(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

pub fn compute_loiter_orbit(
    cfg: &LoiterOrbitConfig,
    x: f64,
    y: f64,
    z: f64,
) -> Result<LoiterOrbitCommand, LoiterOrbitError> {
    validate_config(cfg)?;
    if !x.is_finite() || !y.is_finite() || !z.is_finite() {
        return Err(LoiterOrbitError::NonFiniteInput);
    }
    let dx = x - cfg.center_x;
    let dy = y - cfg.center_y;
    let d = dx.hypot(dy);
    let cross_track_error = d - cfg.radius;
    let phi = if d < 1e-9 { 0.0 } else { dy.atan2(dx) };
    let dir_sign = match cfg.direction {
        OrbitDirection::Ccw => 1.0,
        OrbitDirection::Cw => -1.0,
    };
    let approach = (cfg.k_orbit * cross_track_error / cfg.radius).atan();
    let heading_rad = normalize_angle(phi + dir_sign * (std::f64::consts::FRAC_PI_2 + approach));
    let vertical_rate =
        (cfg.k_alt * (cfg.center_z - z)).clamp(-cfg.max_climb_rate, cfg.max_climb_rate);
    Ok(LoiterOrbitCommand {
        heading_rad,
        cross_track_error,
        vertical_rate,
        radial_distance: d,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn base_cfg(direction: OrbitDirection) -> LoiterOrbitConfig {
        LoiterOrbitConfig {
            center_x: 0.0,
            center_y: 0.0,
            center_z: 100.0,
            radius: 50.0,
            direction,
            k_orbit: 1.0,
            k_alt: 0.5,
            max_climb_rate: 5.0,
        }
    }

    #[test]
    fn on_orbit_tangent_ccw_and_cw() {
        let ccw = compute_loiter_orbit(&base_cfg(OrbitDirection::Ccw), 50.0, 0.0, 100.0).unwrap();
        assert!((ccw.heading_rad - FRAC_PI_2).abs() < 1e-9);
        assert!(ccw.cross_track_error.abs() < 1e-9);
        let cw = compute_loiter_orbit(&base_cfg(OrbitDirection::Cw), 50.0, 0.0, 100.0).unwrap();
        assert!((cw.heading_rad + FRAC_PI_2).abs() < 1e-9);
    }

    #[test]
    fn radial_convergence_and_altitude_clamp() {
        let cmd = compute_loiter_orbit(&base_cfg(OrbitDirection::Ccw), 100.0, 0.0, 50.0).unwrap();
        assert!((cmd.cross_track_error - 50.0).abs() < 1e-9);
        assert!(cmd.heading_rad > FRAC_PI_2);
        assert!((cmd.vertical_rate - 5.0).abs() < 1e-9);
    }

    #[test]
    fn rejects_invalid_inputs() {
        let mut cfg = base_cfg(OrbitDirection::Ccw);
        assert_eq!(
            compute_loiter_orbit(&cfg, f64::NAN, 0.0, 0.0),
            Err(LoiterOrbitError::NonFiniteInput)
        );
        cfg.radius = 0.0;
        assert_eq!(
            compute_loiter_orbit(&cfg, 10.0, 0.0, 0.0),
            Err(LoiterOrbitError::InvalidRadius)
        );
        cfg.radius = 50.0;
        cfg.k_orbit = 0.0;
        assert_eq!(
            compute_loiter_orbit(&cfg, 10.0, 0.0, 0.0),
            Err(LoiterOrbitError::InvalidGain)
        );
    }
}
