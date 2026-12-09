//! Fixed-wing coordinated level turn calculator.

/// Standard gravitational acceleration (m/s^2).
pub const GRAVITY_MPS2: f64 = 9.80665;

/// Input parameters for a coordinated level turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurnConfig {
    pub airspeed_mps: f64,
    pub turn_rate_rps: f64,
    pub max_bank_rad: f64,
}

/// Output metrics of a coordinated level turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurnResult {
    pub bank_angle_rad: f64,
    pub turn_radius_m: f64,
    pub load_factor_g: f64,
    pub stall_speed_multiplier: f64,
}

/// Validation errors for coordinated turn inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TurnError {
    InvalidAirspeed,
    InvalidTurnRate,
    InvalidMaxBank,
}

pub(crate) fn validate_config(cfg: &TurnConfig) -> Result<(), TurnError> {
    if !cfg.airspeed_mps.is_finite() || cfg.airspeed_mps <= 0.0 {
        return Err(TurnError::InvalidAirspeed);
    }
    if !cfg.turn_rate_rps.is_finite() {
        return Err(TurnError::InvalidTurnRate);
    }
    let half_pi = std::f64::consts::FRAC_PI_2;
    if !cfg.max_bank_rad.is_finite() || cfg.max_bank_rad <= 0.0 || cfg.max_bank_rad >= half_pi {
        return Err(TurnError::InvalidMaxBank);
    }
    Ok(())
}

/// Compute bank angle, turn radius, load factor, and stall-speed multiplier.
pub fn compute_coordinated_turn(cfg: &TurnConfig) -> Result<TurnResult, TurnError> {
    validate_config(cfg)?;
    let raw_bank = (cfg.airspeed_mps * cfg.turn_rate_rps / GRAVITY_MPS2).atan();
    let bank_angle_rad = raw_bank.clamp(-cfg.max_bank_rad, cfg.max_bank_rad);
    let cos_bank = bank_angle_rad.cos();
    let load_factor_g = 1.0 / cos_bank;
    let stall_speed_multiplier = load_factor_g.sqrt();
    let tan_abs = bank_angle_rad.abs().tan();
    let turn_radius_m = if tan_abs < 1e-12 {
        f64::INFINITY
    } else {
        (cfg.airspeed_mps * cfg.airspeed_mps) / (GRAVITY_MPS2 * tan_abs)
    };
    Ok(TurnResult {
        bank_angle_rad,
        turn_radius_m,
        load_factor_g,
        stall_speed_multiplier,
    })
}
