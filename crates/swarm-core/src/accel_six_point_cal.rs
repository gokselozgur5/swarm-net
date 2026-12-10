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
