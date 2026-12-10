//! ZYX aerospace Euler roll/pitch/yaw to 3x3 Direction Cosine Matrix (DCM) rotation.

/// Euler angles in radians using aerospace ZYX (yaw-pitch-roll) convention.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EulerAngles {
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub yaw_rad: f64,
}

/// 3x3 Direction Cosine Matrix (row-major) mapping body frame vectors to NED frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Dcm3x3 {
    pub data: [[f64; 3]; 3],
}

/// Errors returned by Euler-DCM conversion and rotation operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EulerDcmError {
    NonFiniteInput,
    NonFiniteMatrix,
}

impl EulerAngles {
    /// Creates validated Euler angles after checking finiteness.
    pub fn new(roll_rad: f64, pitch_rad: f64, yaw_rad: f64) -> Result<Self, EulerDcmError> {
        if !roll_rad.is_finite() || !pitch_rad.is_finite() || !yaw_rad.is_finite() {
            return Err(EulerDcmError::NonFiniteInput);
        }
        Ok(Self {
            roll_rad,
            pitch_rad,
            yaw_rad,
        })
    }
}

pub(crate) fn validate_vec3(v: [f64; 3]) -> Result<(), EulerDcmError> {
    if v.iter().all(|x| x.is_finite()) {
        Ok(())
    } else {
        Err(EulerDcmError::NonFiniteInput)
    }
}

impl Dcm3x3 {
    /// Builds a body-to-NED DCM from ZYX aerospace Euler angles (roll, pitch, yaw).
    pub fn from_euler(angles: EulerAngles) -> Self {
        let (sr, cr) = angles.roll_rad.sin_cos();
        let (sp, cp) = angles.pitch_rad.sin_cos();
        let (sy, cy) = angles.yaw_rad.sin_cos();
        Self {
            data: [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ],
        }
    }

    /// Rotates a 3D vector from body frame to NED frame.
    pub fn body_to_ned(&self, v: [f64; 3]) -> Result<[f64; 3], EulerDcmError> {
        validate_vec3(v)?;
        let d = &self.data;
        Ok([
            d[0][0] * v[0] + d[0][1] * v[1] + d[0][2] * v[2],
            d[1][0] * v[0] + d[1][1] * v[1] + d[1][2] * v[2],
            d[2][0] * v[0] + d[2][1] * v[1] + d[2][2] * v[2],
        ])
    }

    /// Rotates a 3D vector from NED frame to body frame using the transpose.
    pub fn ned_to_body(&self, v: [f64; 3]) -> Result<[f64; 3], EulerDcmError> {
        validate_vec3(v)?;
        let d = &self.data;
        Ok([
            d[0][0] * v[0] + d[1][0] * v[1] + d[2][0] * v[2],
            d[0][1] * v[0] + d[1][1] * v[1] + d[2][1] * v[2],
            d[0][2] * v[0] + d[1][2] * v[1] + d[2][2] * v[2],
        ])
    }

    /// Extracts ZYX Euler angles with gimbal-lock handling near pitch = +/-90 deg.
    pub fn to_euler(&self) -> Result<EulerAngles, EulerDcmError> {
        if self.data.iter().flatten().any(|x| !x.is_finite()) {
            return Err(EulerDcmError::NonFiniteMatrix);
        }
        let d = &self.data;
        let sin_pitch = (-d[2][0]).clamp(-1.0, 1.0);
        let pitch_rad = sin_pitch.asin();
        if (1.0 - sin_pitch.abs()) < 1e-7 {
            let yaw_rad = (-d[0][1]).atan2(d[1][1]);
            return Ok(EulerAngles {
                roll_rad: 0.0,
                pitch_rad,
                yaw_rad,
            });
        }
        let roll_rad = d[2][1].atan2(d[2][2]);
        let yaw_rad = d[1][0].atan2(d[0][0]);
        Ok(EulerAngles {
            roll_rad,
            pitch_rad,
            yaw_rad,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn approx_eq(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn identity_and_roundtrip_vector_rotation() {
        let e = EulerAngles::new(0.2, -0.3, 0.7).unwrap();
        let dcm = Dcm3x3::from_euler(e);
        let v = [1.5, -2.0, 0.5];
        let ned = dcm.body_to_ned(v).unwrap();
        let back = dcm.ned_to_body(ned).unwrap();
        for i in 0..3 {
            assert!(approx_eq(v[i], back[i], 1e-12));
        }
    }

    #[test]
    fn yaw_90_rotates_body_x_to_ned_east() {
        let e = EulerAngles::new(0.0, 0.0, FRAC_PI_2).unwrap();
        let ned = Dcm3x3::from_euler(e).body_to_ned([1.0, 0.0, 0.0]).unwrap();
        assert!(approx_eq(ned[0], 0.0, 1e-12));
        assert!(approx_eq(ned[1], 1.0, 1e-12));
        assert!(approx_eq(ned[2], 0.0, 1e-12));
    }

    #[test]
    fn inverse_euler_and_gimbal_lock() {
        let e = EulerAngles::new(0.25, -0.4, 1.1).unwrap();
        let rec = Dcm3x3::from_euler(e).to_euler().unwrap();
        assert!(approx_eq(rec.roll_rad, e.roll_rad, 1e-12));
        assert!(approx_eq(rec.pitch_rad, e.pitch_rad, 1e-12));
        assert!(approx_eq(rec.yaw_rad, e.yaw_rad, 1e-12));

        let gl = EulerAngles::new(0.3, FRAC_PI_2, 0.8).unwrap();
        let gl_rec = Dcm3x3::from_euler(gl).to_euler().unwrap();
        assert!(approx_eq(gl_rec.pitch_rad, FRAC_PI_2, 1e-7));
        assert_eq!(gl_rec.roll_rad, 0.0);
    }

    #[test]
    fn rejects_non_finite_inputs() {
        assert_eq!(
            EulerAngles::new(f64::NAN, 0.0, 0.0),
            Err(EulerDcmError::NonFiniteInput)
        );
        let dcm = Dcm3x3::from_euler(EulerAngles::new(0.0, 0.0, 0.0).unwrap());
        assert_eq!(
            dcm.body_to_ned([f64::INFINITY, 0.0, 0.0]),
            Err(EulerDcmError::NonFiniteInput)
        );
    }
}
