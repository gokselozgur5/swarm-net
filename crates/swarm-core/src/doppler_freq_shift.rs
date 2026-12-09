//! 3D relative-velocity RF Doppler frequency-shift and carrier pre-compensation.

pub const SPEED_OF_LIGHT_MPS: f64 = 299_792_458.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DopplerError {
    NonFiniteInput,
    InvalidCarrierFreq,
    ZeroSeparation,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DopplerResult {
    pub radial_velocity_mps: f64,
    pub doppler_shift_hz: f64,
    pub received_freq_hz: f64,
    pub precomp_tx_freq_hz: f64,
}

pub fn validate_vec3(v: [f64; 3]) -> Result<(), DopplerError> {
    if v.iter().all(|x| x.is_finite()) {
        Ok(())
    } else {
        Err(DopplerError::NonFiniteInput)
    }
}

pub fn validate_inputs(
    tx_pos: [f64; 3],
    tx_vel: [f64; 3],
    rx_pos: [f64; 3],
    rx_vel: [f64; 3],
    carrier_hz: f64,
) -> Result<(), DopplerError> {
    validate_vec3(tx_pos)?;
    validate_vec3(tx_vel)?;
    validate_vec3(rx_pos)?;
    validate_vec3(rx_vel)?;
    if !carrier_hz.is_finite() || carrier_hz <= 0.0 {
        return Err(DopplerError::InvalidCarrierFreq);
    }
    Ok(())
}
