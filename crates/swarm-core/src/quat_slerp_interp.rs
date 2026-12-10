/// Unit quaternion `[w, x, y, z]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quat {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// Errors returned by quaternion SLERP and slew operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlerpError {
    NonFinite,
    ZeroNorm,
    InvalidT,
    InvalidSlewParams,
}

/// Validate finiteness and normalize a quaternion.
pub fn normalize_quat(q: Quat) -> Result<Quat, SlerpError> {
    if !q.w.is_finite() || !q.x.is_finite() || !q.y.is_finite() || !q.z.is_finite() {
        return Err(SlerpError::NonFinite);
    }
    let norm = (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
    if norm <= 1e-12 {
        return Err(SlerpError::ZeroNorm);
    }
    Ok(Quat {
        w: q.w / norm,
        x: q.x / norm,
        y: q.y / norm,
        z: q.z / norm,
    })
}

/// Validate interpolation parameter `t` in `[0.0, 1.0]`.
pub fn validate_t(t: f64) -> Result<f64, SlerpError> {
    if !t.is_finite() || !(0.0..=1.0).contains(&t) {
        return Err(SlerpError::InvalidT);
    }
    Ok(t)
}

fn quat_dot(a: Quat, b: Quat) -> f64 {
    a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z
}

/// Shortest-arc SLERP between two quaternions with NLERP fallback.
pub fn quat_slerp(q0: Quat, q1: Quat, t: f64) -> Result<Quat, SlerpError> {
    let t = validate_t(t)?;
    let a = normalize_quat(q0)?;
    let mut b = normalize_quat(q1)?;
    let mut dot = quat_dot(a, b);
    if dot < 0.0 {
        b = Quat {
            w: -b.w,
            x: -b.x,
            y: -b.y,
            z: -b.z,
        };
        dot = -dot;
    }
    let dot = dot.clamp(-1.0, 1.0);
    if dot > 0.9995 {
        return normalize_quat(Quat {
            w: a.w + t * (b.w - a.w),
            x: a.x + t * (b.x - a.x),
            y: a.y + t * (b.y - a.y),
            z: a.z + t * (b.z - a.z),
        });
    }
    let theta = dot.acos();
    let sin_theta = theta.sin();
    let w0 = ((1.0 - t) * theta).sin() / sin_theta;
    let w1 = (t * theta).sin() / sin_theta;
    normalize_quat(Quat {
        w: w0 * a.w + w1 * b.w,
        x: w0 * a.x + w1 * b.x,
        y: w0 * a.y + w1 * b.y,
        z: w0 * a.z + w1 * b.z,
    })
}

/// Geodesic angular distance in radians `[0, pi]` between two quaternions.
pub fn quat_geodesic_angle(q0: Quat, q1: Quat) -> Result<f64, SlerpError> {
    let a = normalize_quat(q0)?;
    let b = normalize_quat(q1)?;
    let dot = quat_dot(a, b).abs().clamp(0.0, 1.0);
    Ok(2.0 * dot.acos())
}

/// Constant-rate attitude slew step toward `q_target`.
pub fn quat_slew_step(
    q_cur: Quat,
    q_target: Quat,
    max_rate: f64,
    dt: f64,
) -> Result<Quat, SlerpError> {
    if !max_rate.is_finite() || !dt.is_finite() || max_rate < 0.0 || dt < 0.0 {
        return Err(SlerpError::InvalidSlewParams);
    }
    let angle = quat_geodesic_angle(q_cur, q_target)?;
    if angle <= 1e-12 || max_rate * dt >= angle {
        return normalize_quat(q_target);
    }
    quat_slerp(q_cur, q_target, (max_rate * dt) / angle)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn test_slerp_midpoint_and_antipodal() {
        let q0 = Quat {
            w: 1.0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let q1 = Quat {
            w: -FRAC_PI_2.cos(),
            x: 0.0,
            y: 0.0,
            z: -FRAC_PI_2.sin(),
        };
        let mid = quat_slerp(q0, q1, 0.5).unwrap();
        let angle = quat_geodesic_angle(q0, mid).unwrap();
        assert!((angle - FRAC_PI_2).abs() < 1e-6);
    }

    #[test]
    fn test_slerp_nlerp_fallback() {
        let q0 = Quat {
            w: 1.0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let q1 = Quat {
            w: 1.0,
            x: 1e-5,
            y: 0.0,
            z: 0.0,
        };
        let res = quat_slerp(q0, q1, 0.5).unwrap();
        let norm = (res.w * res.w + res.x * res.x + res.y * res.y + res.z * res.z).sqrt();
        assert!((norm - 1.0).abs() < 1e-12);
    }

    #[test]
    fn test_geodesic_angle_and_slew_step() {
        let q0 = Quat {
            w: 1.0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let q1 = Quat {
            w: 0.0,
            x: 0.0,
            y: 0.0,
            z: 1.0,
        };
        assert!((quat_geodesic_angle(q0, q1).unwrap() - std::f64::consts::PI).abs() < 1e-9);
        let step = quat_slew_step(q0, q1, 1.0, 0.5).unwrap();
        assert!((quat_geodesic_angle(q0, step).unwrap() - 0.5).abs() < 1e-6);
        let done = quat_slew_step(q0, q1, 10.0, 1.0).unwrap();
        assert!((quat_geodesic_angle(done, q1).unwrap()).abs() < 1e-9);
    }

    #[test]
    fn test_guards_reject_invalid_inputs() {
        let q0 = Quat {
            w: 1.0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            normalize_quat(Quat {
                w: f64::NAN,
                x: 0.0,
                y: 0.0,
                z: 0.0
            }),
            Err(SlerpError::NonFinite)
        );
        assert_eq!(
            normalize_quat(Quat {
                w: 0.0,
                x: 0.0,
                y: 0.0,
                z: 0.0
            }),
            Err(SlerpError::ZeroNorm)
        );
        assert_eq!(quat_slerp(q0, q0, -0.1), Err(SlerpError::InvalidT));
        assert_eq!(
            quat_slew_step(q0, q0, -1.0, 0.1),
            Err(SlerpError::InvalidSlewParams)
        );
    }
}
