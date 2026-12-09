//! 6-position static accelerometer bias and axis scale-factor calibrator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelSixPointConfig {
    pub gravity_mps2: f64,
    pub min_axis_span_mps2: f64,
    pub max_residual_mps2: f64,
}

impl Default for AccelSixPointConfig {
    fn default() -> Self {
        Self {
            gravity_mps2: 9.80665,
            min_axis_span_mps2: 5.0,
            max_residual_mps2: 0.25,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SixPointReadings {
    pub pos_x: [f64; 3],
    pub neg_x: [f64; 3],
    pub pos_y: [f64; 3],
    pub neg_y: [f64; 3],
    pub pos_z: [f64; 3],
    pub neg_z: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelCalParams {
    pub bias: [f64; 3],
    pub scale: [f64; 3],
    pub max_residual_mps2: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccelCalError {
    InvalidConfig,
    NonFiniteInput,
    DegenerateSpan,
    ResidualExceeded,
}

pub(crate) fn validate_config(cfg: &AccelSixPointConfig) -> Result<(), AccelCalError> {
    let ok = cfg.gravity_mps2.is_finite()
        && cfg.gravity_mps2 > 0.0
        && cfg.min_axis_span_mps2.is_finite()
        && cfg.min_axis_span_mps2 > 0.0
        && cfg.max_residual_mps2.is_finite()
        && cfg.max_residual_mps2 >= 0.0;
    if ok {
        Ok(())
    } else {
        Err(AccelCalError::InvalidConfig)
    }
}

pub(crate) fn validate_vec3(v: [f64; 3]) -> Result<(), AccelCalError> {
    if v.iter().all(|x| x.is_finite()) {
        Ok(())
    } else {
        Err(AccelCalError::NonFiniteInput)
    }
}

pub fn apply_accel_cal(params: &AccelCalParams, raw: [f64; 3]) -> Result<[f64; 3], AccelCalError> {
    validate_vec3(raw)?;
    Ok([
        (raw[0] - params.bias[0]) * params.scale[0],
        (raw[1] - params.bias[1]) * params.scale[1],
        (raw[2] - params.bias[2]) * params.scale[2],
    ])
}

pub fn gravity_residual(
    params: &AccelCalParams,
    raw: [f64; 3],
    gravity_mps2: f64,
) -> Result<f64, AccelCalError> {
    let c = apply_accel_cal(params, raw)?;
    let norm = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt();
    Ok((norm - gravity_mps2).abs())
}

pub fn calibrate_six_point(
    r: &SixPointReadings,
    cfg: &AccelSixPointConfig,
) -> Result<AccelCalParams, AccelCalError> {
    validate_config(cfg)?;
    let faces = [r.pos_x, r.neg_x, r.pos_y, r.neg_y, r.pos_z, r.neg_z];
    for f in faces {
        validate_vec3(f)?;
    }
    let pairs = [
        (r.pos_x[0], r.neg_x[0]),
        (r.pos_y[1], r.neg_y[1]),
        (r.pos_z[2], r.neg_z[2]),
    ];
    let mut bias = [0.0; 3];
    let mut scale = [0.0; 3];
    for (i, (pos, neg)) in pairs.into_iter().enumerate() {
        let span = pos - neg;
        if !span.is_finite() || span < cfg.min_axis_span_mps2 {
            return Err(AccelCalError::DegenerateSpan);
        }
        bias[i] = 0.5 * (pos + neg);
        scale[i] = (2.0 * cfg.gravity_mps2) / span;
    }
    let mut params = AccelCalParams {
        bias,
        scale,
        max_residual_mps2: 0.0,
    };
    for f in faces {
        let res = gravity_residual(&params, f, cfg.gravity_mps2)?;
        if res > params.max_residual_mps2 {
            params.max_residual_mps2 = res;
        }
    }
    if params.max_residual_mps2 > cfg.max_residual_mps2 {
        return Err(AccelCalError::ResidualExceeded);
    }
    Ok(params)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_readings(bias: [f64; 3], scale: [f64; 3], g: f64) -> SixPointReadings {
        let enc = |v: [f64; 3]| {
            [
                v[0] / scale[0] + bias[0],
                v[1] / scale[1] + bias[1],
                v[2] / scale[2] + bias[2],
            ]
        };
        SixPointReadings {
            pos_x: enc([g, 0.0, 0.0]),
            neg_x: enc([-g, 0.0, 0.0]),
            pos_y: enc([0.0, g, 0.0]),
            neg_y: enc([0.0, -g, 0.0]),
            pos_z: enc([0.0, 0.0, g]),
            neg_z: enc([0.0, 0.0, -g]),
        }
    }

    #[test]
    fn nominal_calibration_and_apply() {
        let cfg = AccelSixPointConfig::default();
        let r = make_readings([0.12, -0.08, 0.25], [1.02, 0.98, 1.05], cfg.gravity_mps2);
        let p = calibrate_six_point(&r, &cfg).unwrap();
        assert!((p.bias[0] - 0.12).abs() < 1e-9);
        assert!((p.scale[1] - 0.98).abs() < 1e-9);
        assert!(p.max_residual_mps2 < 1e-9);
        let c = apply_accel_cal(&p, r.pos_z).unwrap();
        assert!((c[2] - cfg.gravity_mps2).abs() < 1e-9);
    }

    #[test]
    fn rejects_non_finite_degenerate_and_residual() {
        let cfg = AccelSixPointConfig::default();
        let mut r = make_readings([0.0; 3], [1.0; 3], cfg.gravity_mps2);
        r.pos_x[0] = f64::NAN;
        assert_eq!(
            calibrate_six_point(&r, &cfg),
            Err(AccelCalError::NonFiniteInput)
        );
        r.pos_x[0] = 1.0;
        r.neg_x[0] = 0.0;
        assert_eq!(
            calibrate_six_point(&r, &cfg),
            Err(AccelCalError::DegenerateSpan)
        );
        r = make_readings([0.0; 3], [1.0; 3], cfg.gravity_mps2);
        r.pos_x[1] = 2.5;
        assert_eq!(
            calibrate_six_point(&r, &cfg),
            Err(AccelCalError::ResidualExceeded)
        );
    }
}
