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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn approaching_and_receding_shifts() {
        let f0 = 2.4e9;
        let app = compute_doppler_shift(
            [0.0, 0.0, 0.0],
            [50.0, 0.0, 0.0],
            [1000.0, 0.0, 0.0],
            [-50.0, 0.0, 0.0],
            f0,
        )
        .unwrap();
        assert!((app.radial_velocity_mps - 100.0).abs() < 1e-9);
        assert!(app.doppler_shift_hz > 0.0);
        assert!((app.received_freq_hz - (f0 + app.doppler_shift_hz)).abs() < 1e-6);
        assert!((app.precomp_tx_freq_hz - (f0 - app.doppler_shift_hz)).abs() < 1e-6);

        let rec = compute_doppler_shift(
            [0.0, 0.0, 0.0],
            [-30.0, 0.0, 0.0],
            [1000.0, 0.0, 0.0],
            [20.0, 0.0, 0.0],
            f0,
        )
        .unwrap();
        assert!((rec.radial_velocity_mps + 50.0).abs() < 1e-9);
        assert!(rec.doppler_shift_hz < 0.0);
    }

    #[test]
    fn transverse_and_error_guards() {
        let f0 = 5.8e9;
        let tr = compute_doppler_shift(
            [0.0, 0.0, 0.0],
            [0.0, 40.0, 0.0],
            [500.0, 0.0, 0.0],
            [0.0, -20.0, 0.0],
            f0,
        )
        .unwrap();
        assert!(tr.doppler_shift_hz.abs() < 1e-12);
        assert_eq!(
            compute_doppler_shift(
                [f64::NAN, 0.0, 0.0],
                [0.0; 3],
                [1.0, 0.0, 0.0],
                [0.0; 3],
                f0
            ),
            Err(DopplerError::NonFiniteInput)
        );
        assert_eq!(
            compute_doppler_shift([0.0; 3], [0.0; 3], [1.0, 0.0, 0.0], [0.0; 3], 0.0),
            Err(DopplerError::InvalidCarrierFreq)
        );
        assert_eq!(
            compute_doppler_shift([1.0, 2.0, 3.0], [0.0; 3], [1.0, 2.0, 3.0], [0.0; 3], f0),
            Err(DopplerError::ZeroSeparation)
        );
    }
}
