//! 3D Reynolds boids flocking controller.

/// 3D position and velocity state for a single boid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoidState3d {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
}

impl BoidState3d {
    /// Returns true if all position and velocity components are finite.
    pub fn is_valid(&self) -> bool {
        self.pos.iter().all(|v| v.is_finite()) && self.vel.iter().all(|v| v.is_finite())
    }
}

/// Configuration for 3D Reynolds boids flocking.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoidsConfig3d {
    pub neighbor_radius: f64,
    pub separation_radius: f64,
    pub sep_weight: f64,
    pub ali_weight: f64,
    pub coh_weight: f64,
    pub max_speed: f64,
}

impl BoidsConfig3d {
    /// Validates radii, weights, and speed limit against NaN, inf, and negative bounds.
    pub fn is_valid(&self) -> bool {
        self.neighbor_radius.is_finite()
            && self.neighbor_radius > 0.0
            && self.separation_radius.is_finite()
            && self.separation_radius > 0.0
            && self.max_speed.is_finite()
            && self.max_speed > 0.0
            && [self.sep_weight, self.ali_weight, self.coh_weight]
                .iter()
                .all(|w| w.is_finite() && *w >= 0.0)
    }
}

fn clamp_speed(v: [f64; 3], max_speed: f64) -> [f64; 3] {
    let speed = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if speed > max_speed && speed > 0.0 {
        let s = max_speed / speed;
        [v[0] * s, v[1] * s, v[2] * s]
    } else {
        v
    }
}

/// Computes the next 3D velocity for `boids[idx]` using Reynolds separation, alignment, and cohesion.
pub fn compute_flocking_velocity(
    idx: usize,
    boids: &[BoidState3d],
    cfg: &BoidsConfig3d,
) -> Option<[f64; 3]> {
    if !cfg.is_valid() || idx >= boids.len() || !boids[idx].is_valid() {
        return None;
    }
    let me = boids[idx];
    let (mut sep, mut ali, mut coh) = ([0.0; 3], [0.0; 3], [0.0; 3]);
    let (mut sep_n, mut nbr_n) = (0usize, 0usize);
    for (j, other) in boids.iter().enumerate() {
        if j == idx || !other.is_valid() {
            continue;
        }
        let d_vec = [
            me.pos[0] - other.pos[0],
            me.pos[1] - other.pos[1],
            me.pos[2] - other.pos[2],
        ];
        let d2 = d_vec[0] * d_vec[0] + d_vec[1] * d_vec[1] + d_vec[2] * d_vec[2];
        let d = d2.sqrt();
        if d > 0.0 && d <= cfg.neighbor_radius {
            nbr_n += 1;
            for k in 0..3 {
                ali[k] += other.vel[k];
                coh[k] += other.pos[k];
                if d <= cfg.separation_radius {
                    sep[k] += d_vec[k] / d2;
                }
            }
            if d <= cfg.separation_radius {
                sep_n += 1;
            }
        }
    }
    let mut out = me.vel;
    if sep_n > 0 {
        for k in 0..3 {
            out[k] += cfg.sep_weight * (sep[k] / sep_n as f64);
        }
    }
    if nbr_n > 0 {
        let n = nbr_n as f64;
        for k in 0..3 {
            out[k] += cfg.ali_weight * (ali[k] / n - me.vel[k]);
            out[k] += cfg.coh_weight * (coh[k] / n - me.pos[k]);
        }
    }
    Some(clamp_speed(out, cfg.max_speed))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_cfg() -> BoidsConfig3d {
        BoidsConfig3d {
            neighbor_radius: 10.0,
            separation_radius: 2.0,
            sep_weight: 1.5,
            ali_weight: 0.5,
            coh_weight: 0.5,
            max_speed: 5.0,
        }
    }

    #[test]
    fn test_invalid_config_and_nan_guards() {
        let mut cfg = default_cfg();
        cfg.max_speed = 0.0;
        let b = [BoidState3d {
            pos: [0.0; 3],
            vel: [1.0, 0.0, 0.0],
        }];
        assert!(compute_flocking_velocity(0, &b, &cfg).is_none());
        let nan_b = [BoidState3d {
            pos: [f64::NAN, 0.0, 0.0],
            vel: [0.0; 3],
        }];
        assert!(compute_flocking_velocity(0, &nan_b, &default_cfg()).is_none());
    }

    #[test]
    fn test_separation_and_speed_clamp() {
        let cfg = default_cfg();
        let b = [
            BoidState3d {
                pos: [0.0, 0.0, 0.0],
                vel: [0.0; 3],
            },
            BoidState3d {
                pos: [0.5, 0.0, 0.0],
                vel: [0.0; 3],
            },
        ];
        let v = compute_flocking_velocity(0, &b, &cfg).unwrap();
        assert!(v[0] < 0.0);
        let speed = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        assert!(speed <= cfg.max_speed + 1e-9);
    }

    #[test]
    fn test_outside_neighbor_radius_ignored() {
        let cfg = default_cfg();
        let b = [
            BoidState3d {
                pos: [0.0; 3],
                vel: [1.0, 0.0, 0.0],
            },
            BoidState3d {
                pos: [50.0, 0.0, 0.0],
                vel: [0.0, 4.0, 0.0],
            },
        ];
        let v = compute_flocking_velocity(0, &b, &cfg).unwrap();
        assert!((v[0] - 1.0).abs() < 1e-9 && v[1].abs() < 1e-9 && v[2].abs() < 1e-9);
    }
}
