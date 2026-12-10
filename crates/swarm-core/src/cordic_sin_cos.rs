//! Iterative shift-and-add CORDIC evaluator for embedded flight controllers.

/// Errors returned by CORDIC evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CordicError {
    /// Input value is NaN or infinite.
    NonFiniteInput,
    /// Iteration count must be between 1 and 52.
    InvalidIterations,
}

/// Configuration for the CORDIC evaluator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CordicConfig {
    /// Number of CORDIC micro-rotation steps (1..=52).
    pub iterations: usize,
}

impl Default for CordicConfig {
    fn default() -> Self {
        Self { iterations: 24 }
    }
}

/// Result of rotation-mode CORDIC evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SinCosResult {
    pub sin: f64,
    pub cos: f64,
}

/// Result of vectoring-mode CORDIC evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Atan2HypotResult {
    pub angle_rad: f64,
    pub hypot: f64,
}

pub(crate) fn validate_config(config: CordicConfig) -> Result<usize, CordicError> {
    if config.iterations == 0 || config.iterations > 52 {
        return Err(CordicError::InvalidIterations);
    }
    Ok(config.iterations)
}

pub(crate) fn validate_finite(val: f64) -> Result<f64, CordicError> {
    if !val.is_finite() {
        return Err(CordicError::NonFiniteInput);
    }
    Ok(val)
}

fn cordic_gain(iterations: usize) -> f64 {
    (0..iterations).fold(1.0, |acc, i| {
        let p = 0.5_f64.powi(2 * i as i32);
        acc / (1.0 + p).sqrt()
    })
}

/// Evaluates `sin(angle_rad)` and `cos(angle_rad)` via rotation-mode CORDIC.
pub fn cordic_sin_cos(angle_rad: f64, config: CordicConfig) -> Result<SinCosResult, CordicError> {
    let n = validate_config(config)?;
    let mut theta = validate_finite(angle_rad)?.rem_euclid(std::f64::consts::TAU);
    if theta > std::f64::consts::PI {
        theta -= std::f64::consts::TAU;
    }
    let mut sign = 1.0;
    if theta > std::f64::consts::FRAC_PI_2 {
        theta -= std::f64::consts::PI;
        sign = -1.0;
    } else if theta < -std::f64::consts::FRAC_PI_2 {
        theta += std::f64::consts::PI;
        sign = -1.0;
    }
    let (mut x, mut y, mut z) = (cordic_gain(n), 0.0, theta);
    for i in 0..n {
        let step = 0.5_f64.powi(i as i32);
        let d = if z >= 0.0 { 1.0 } else { -1.0 };
        let nx = x - d * y * step;
        let ny = y + d * x * step;
        x = nx;
        y = ny;
        z -= d * step.atan();
    }
    Ok(SinCosResult {
        sin: y * sign,
        cos: x * sign,
    })
}

/// Evaluates `atan2(y, x)` and `hypot(x, y)` via vectoring-mode CORDIC.
pub fn cordic_atan2_hypot(
    y: f64,
    x: f64,
    config: CordicConfig,
) -> Result<Atan2HypotResult, CordicError> {
    let n = validate_config(config)?;
    let (mut vx, mut vy) = (validate_finite(x)?, validate_finite(y)?);
    if vx == 0.0 && vy == 0.0 {
        return Ok(Atan2HypotResult {
            angle_rad: 0.0,
            hypot: 0.0,
        });
    }
    let mut offset = 0.0;
    if vx < 0.0 {
        offset = if vy >= 0.0 {
            std::f64::consts::PI
        } else {
            -std::f64::consts::PI
        };
        vx = -vx;
        vy = -vy;
    }
    let mut z = 0.0;
    for i in 0..n {
        let step = 0.5_f64.powi(i as i32);
        let d = if vy >= 0.0 { -1.0 } else { 1.0 };
        let nx = vx - d * vy * step;
        let ny = vy + d * vx * step;
        vx = nx;
        vy = ny;
        z -= d * step.atan();
    }
    Ok(Atan2HypotResult {
        angle_rad: z + offset,
        hypot: vx * cordic_gain(n),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_sin_cos_all_quadrants() {
        let cfg = CordicConfig::default();
        for deg in (-360..=360).step_by(15) {
            let rad = (deg as f64).to_radians();
            let res = cordic_sin_cos(rad, cfg).unwrap();
            assert!((res.sin - rad.sin()).abs() < 1e-6);
            assert!((res.cos - rad.cos()).abs() < 1e-6);
        }
    }

    #[test]
    fn test_atan2_hypot_quadrants_and_origin() {
        let cfg = CordicConfig::default();
        let origin = cordic_atan2_hypot(0.0, 0.0, cfg).unwrap();
        assert_eq!(origin.angle_rad, 0.0);
        assert_eq!(origin.hypot, 0.0);
        for &(y, x) in &[(3.0, 4.0), (4.0, -3.0), (-3.0, -4.0), (-4.0, 3.0)] {
            let res = cordic_atan2_hypot(y, x, cfg).unwrap();
            assert!((res.angle_rad - y.atan2(x)).abs() < 1e-6);
            assert!((res.hypot - y.hypot(x)).abs() < 1e-5);
        }
    }

    #[test]
    fn test_guards() {
        let cfg = CordicConfig::default();
        assert_eq!(
            cordic_sin_cos(f64::NAN, cfg),
            Err(CordicError::NonFiniteInput)
        );
        assert_eq!(
            cordic_atan2_hypot(1.0, f64::INFINITY, cfg),
            Err(CordicError::NonFiniteInput)
        );
        assert_eq!(
            cordic_sin_cos(0.5, CordicConfig { iterations: 0 }),
            Err(CordicError::InvalidIterations)
        );
        assert_eq!(
            cordic_sin_cos(0.5, CordicConfig { iterations: 53 }),
            Err(CordicError::InvalidIterations)
        );
    }
}
