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
        b = Quat { w: -b.w, x: -b.x, y: -b.y, z: -b.z };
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
pub fn quat_slew_step(q_cur: Quat, q_target: Quat, max_rate: f64, dt: f64) -> Result<Quat, SlerpError> {
    if !max_rate.is_finite() || !dt.is_finite() || max_rate < 0.0 || dt < 0.0 {
        return Err(SlerpError::InvalidSlewParams);
    }
    let angle = quat_geodesic_angle(q_cur, q_target)?;
    if angle <= 1e-12 || max_rate * dt >= angle {
        return normalize_quat(q_target);
    }
    quat_slerp(q_cur, q_target, (max_rate * dt) / angle)
}
