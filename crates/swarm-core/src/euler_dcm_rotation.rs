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
