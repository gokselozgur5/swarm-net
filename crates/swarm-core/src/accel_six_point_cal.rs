#[rustfmt::skip]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelSample { pub x: f64, pub y: f64, pub z: f64 }
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SixPointSamples {
    pub pos_x: AccelSample,
    pub neg_x: AccelSample,
    pub pos_y: AccelSample,
    pub neg_y: AccelSample,
    pub pos_z: AccelSample,
    pub neg_z: AccelSample,
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelCal {
    pub bias_x: f64,
    pub bias_y: f64,
    pub bias_z: f64,
    pub scale_x: f64,
    pub scale_y: f64,
    pub scale_z: f64,
}
pub fn validate_six_point(samples: &SixPointSamples, gravity_mps2: f64) -> Result<(), String> {
    if !gravity_mps2.is_finite() || gravity_mps2 <= 0.0 {
        return Err("gravity_mps2 must be finite and > 0".into());
    }
    for (name, sample) in [
        ("pos_x", samples.pos_x),
        ("neg_x", samples.neg_x),
        ("pos_y", samples.pos_y),
        ("neg_y", samples.neg_y),
        ("pos_z", samples.pos_z),
        ("neg_z", samples.neg_z),
    ] {
        for (axis, value) in [("x", sample.x), ("y", sample.y), ("z", sample.z)] {
            if !value.is_finite() {
                return Err(format!("{name}.{axis} must be finite"));
            }
        }
    }
    let dx = samples.pos_x.x - samples.neg_x.x;
    let dy = samples.pos_y.y - samples.neg_y.y;
    let dz = samples.pos_z.z - samples.neg_z.z;
    if dx == 0.0 || dy == 0.0 || dz == 0.0 {
        return Err("scale denominator is zero".into());
    }
    Ok(())
}

pub fn calibrate(samples: &SixPointSamples, gravity_mps2: f64) -> Result<AccelCal, String> {
    validate_six_point(samples, gravity_mps2)?;
    let bias_x = (samples.pos_x.x + samples.neg_x.x) / 2.0;
    let bias_y = (samples.pos_y.y + samples.neg_y.y) / 2.0;
    let bias_z = (samples.pos_z.z + samples.neg_z.z) / 2.0;
    let scale_x = (samples.pos_x.x - samples.neg_x.x) / (2.0 * gravity_mps2);
    let scale_y = (samples.pos_y.y - samples.neg_y.y) / (2.0 * gravity_mps2);
    let scale_z = (samples.pos_z.z - samples.neg_z.z) / (2.0 * gravity_mps2);
    Ok(AccelCal {
        bias_x,
        bias_y,
        bias_z,
        scale_x,
        scale_y,
        scale_z,
    })
}

pub fn correct(cal: &AccelCal, sample: AccelSample) -> AccelSample {
    AccelSample {
        x: (sample.x - cal.bias_x) / cal.scale_x,
        y: (sample.y - cal.bias_y) / cal.scale_y,
        z: (sample.z - cal.bias_z) / cal.scale_z,
    }
}

pub fn gravity_residual(sample: AccelSample, gravity_mps2: f64) -> f64 {
    (sample.x.hypot(sample.y).hypot(sample.z) - gravity_mps2).abs()
}

#[cfg(test)]
mod tests {
    use super::*;

    const G: f64 = 9.80665;

    fn sample(x: f64, y: f64, z: f64) -> AccelSample {
        AccelSample { x, y, z }
    }

    fn nominal() -> SixPointSamples {
        SixPointSamples {
            pos_x: sample(10.0, 0.1, -0.1),
            neg_x: sample(-9.6, 0.1, -0.1),
            pos_y: sample(0.0, 10.2, 0.0),
            neg_y: sample(0.0, -9.4, 0.0),
            pos_z: sample(0.0, 0.0, 9.9),
            neg_z: sample(0.0, 0.0, -9.7),
        }
    }

    fn near(value: f64, expected: f64) {
        assert!((value - expected).abs() < 1e-9);
    }

    #[test]
    fn test_rejects_bad_gravity_nan_and_zero_scale() {
        assert!(calibrate(&nominal(), 0.0).is_err());
        assert!(calibrate(&nominal(), f64::NAN).is_err());
        let mut bad = nominal();
        bad.pos_x.x = 1.0;
        bad.neg_x.x = 1.0;
        assert!(calibrate(&bad, G).is_err());
    }

    #[test]
    fn test_nominal_bias_scale_correct_and_residual() {
        let cal = calibrate(&nominal(), G).unwrap();
        near(cal.bias_x, 0.2);
        near(cal.bias_y, 0.4);
        near(cal.bias_z, 0.1);
        near(cal.scale_x, 0.9993218887183698);
        near(cal.scale_y, 0.9993218887183698);
        near(cal.scale_z, 0.9993218887183698);
        let corrected = correct(&cal, sample(10.0, 0.1, -0.1));
        near(corrected.x, 9.80665);
        near(corrected.y, -0.3002035714285709);
        near(corrected.z, -0.2001357142857148);
        near(gravity_residual(corrected, G), 0.006634909291644675);
    }
}
