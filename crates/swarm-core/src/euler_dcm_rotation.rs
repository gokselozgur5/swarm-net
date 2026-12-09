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
            return Ok(EulerAngles { roll_rad: 0.0, pitch_rad, yaw_rad });
        }
        let roll_rad = d[2][1].atan2(d[2][2]);
        let yaw_rad = d[1][0].atan2(d[0][0]);
        Ok(EulerAngles { roll_rad, pitch_rad, yaw_rad })
    }
}
