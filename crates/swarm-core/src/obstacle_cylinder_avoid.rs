//! 3D cylindrical obstacle tangent bypass velocity generator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CylinderObstacle {
    pub cx: f64,
    pub cy: f64,
    pub radius: f64,
    pub min_z: f64,
    pub max_z: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AvoidConfig {
    pub safety_margin: f64,
    pub max_speed: f64,
    pub tangent_gain: f64,
    pub radial_gain: f64,
}

impl Default for AvoidConfig {
    fn default() -> Self {
        Self {
            safety_margin: 5.0,
            max_speed: 15.0,
            tangent_gain: 1.0,
            radial_gain: 1.5,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AvoidError {
    InvalidInput(&'static str),
}

pub fn validate_inputs(
    pos: [f64; 3],
    vel: [f64; 3],
    obs: &CylinderObstacle,
    cfg: &AvoidConfig,
) -> Result<(), AvoidError> {
    if pos.iter().chain(vel.iter()).any(|v| !v.is_finite()) {
        return Err(AvoidError::InvalidInput("non-finite position or velocity"));
    }
    if !obs.cx.is_finite()
        || !obs.cy.is_finite()
        || !obs.radius.is_finite()
        || !obs.min_z.is_finite()
        || !obs.max_z.is_finite()
    {
        return Err(AvoidError::InvalidInput("non-finite obstacle parameter"));
    }
    if obs.radius <= 0.0 || obs.min_z > obs.max_z {
        return Err(AvoidError::InvalidInput("invalid cylinder geometry"));
    }
    if !cfg.safety_margin.is_finite()
        || cfg.safety_margin < 0.0
        || !cfg.max_speed.is_finite()
        || cfg.max_speed <= 0.0
        || !cfg.tangent_gain.is_finite()
        || !cfg.radial_gain.is_finite()
    {
        return Err(AvoidError::InvalidInput("invalid avoid config"));
    }
    Ok(())
}

pub fn compute_avoid_velocity(
    pos: [f64; 3],
    vel: [f64; 3],
    obs: &CylinderObstacle,
    cfg: &AvoidConfig,
) -> Result<[f64; 3], AvoidError> {
    validate_inputs(pos, vel, obs, cfg)?;
    if pos[2] < obs.min_z - cfg.safety_margin || pos[2] > obs.max_z + cfg.safety_margin {
        return Ok(vel);
    }
    let (dx, dy) = (pos[0] - obs.cx, pos[1] - obs.cy);
    let dist = dx.hypot(dy);
    let safe_r = obs.radius + cfg.safety_margin;
    if dist >= safe_r {
        return Ok(vel);
    }
    let (nx, ny) = if dist < 1e-6 {
        (1.0, 0.0)
    } else {
        (dx / dist, dy / dist)
    };
    let (t1x, t1y) = (-ny, nx);
    let (tx, ty) = if vel[0] * t1x + vel[1] * t1y >= 0.0 {
        (t1x, t1y)
    } else {
        (ny, -nx)
    };
    let radial = ((safe_r - dist) / safe_r) * cfg.radial_gain * cfg.max_speed;
    let tang = vel[0].hypot(vel[1]).max(cfg.max_speed * 0.5) * cfg.tangent_gain;
    let mut out = [tx * tang + nx * radial, ty * tang + ny * radial, vel[2]];
    let speed = (out[0] * out[0] + out[1] * out[1] + out[2] * out[2]).sqrt();
    if speed > cfg.max_speed {
        let scale = cfg.max_speed / speed;
        out = [out[0] * scale, out[1] * scale, out[2] * scale];
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn obs() -> CylinderObstacle {
        CylinderObstacle {
            cx: 0.0,
            cy: 0.0,
            radius: 10.0,
            min_z: 0.0,
            max_z: 50.0,
        }
    }

    #[test]
    fn test_invalid_inputs_rejected() {
        let cfg = AvoidConfig::default();
        assert!(
            compute_avoid_velocity([f64::NAN, 0.0, 10.0], [1.0, 0.0, 0.0], &obs(), &cfg).is_err()
        );
        let bad_obs = CylinderObstacle {
            radius: -1.0,
            ..obs()
        };
        assert!(compute_avoid_velocity([0.0, 0.0, 10.0], [1.0, 0.0, 0.0], &bad_obs, &cfg).is_err());
    }

    #[test]
    fn test_altitude_clearance_passes_through() {
        let cfg = AvoidConfig::default();
        let vel = [5.0, 2.0, 0.0];
        let out = compute_avoid_velocity([0.0, 0.0, 60.0], vel, &obs(), &cfg).unwrap();
        assert_eq!(out, vel);
    }

    #[test]
    fn test_tangent_bypass_and_speed_cap() {
        let cfg = AvoidConfig::default();
        let out =
            compute_avoid_velocity([-12.0, 1.0, 20.0], [10.0, 0.0, 0.0], &obs(), &cfg).unwrap();
        let speed = (out[0] * out[0] + out[1] * out[1] + out[2] * out[2]).sqrt();
        assert!(speed <= cfg.max_speed + 1e-9);
        assert!(out[1] > 0.0);
    }
}
