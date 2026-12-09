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
