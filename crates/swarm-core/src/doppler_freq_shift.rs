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

pub fn compute_doppler_shift(
    tx_pos: [f64; 3],
    tx_vel: [f64; 3],
    rx_pos: [f64; 3],
    rx_vel: [f64; 3],
    carrier_hz: f64,
) -> Result<DopplerResult, DopplerError> {
    validate_inputs(tx_pos, tx_vel, rx_pos, rx_vel, carrier_hz)?;
    let rel_pos = [
        rx_pos[0] - tx_pos[0],
        rx_pos[1] - tx_pos[1],
        rx_pos[2] - tx_pos[2],
    ];
    let dist_sq = rel_pos[0] * rel_pos[0] + rel_pos[1] * rel_pos[1] + rel_pos[2] * rel_pos[2];
    if dist_sq <= 1e-24 {
        return Err(DopplerError::ZeroSeparation);
    }
    let dist = dist_sq.sqrt();
    let los = [rel_pos[0] / dist, rel_pos[1] / dist, rel_pos[2] / dist];
    let rel_vel = [
        rx_vel[0] - tx_vel[0],
        rx_vel[1] - tx_vel[1],
        rx_vel[2] - tx_vel[2],
    ];
    let closing_vel = -(rel_vel[0] * los[0] + rel_vel[1] * los[1] + rel_vel[2] * los[2]);
    let shift = carrier_hz * (closing_vel / SPEED_OF_LIGHT_MPS);
    Ok(DopplerResult {
        radial_velocity_mps: closing_vel,
        doppler_shift_hz: shift,
        received_freq_hz: carrier_hz + shift,
        precomp_tx_freq_hz: carrier_hz - shift,
    })
}
