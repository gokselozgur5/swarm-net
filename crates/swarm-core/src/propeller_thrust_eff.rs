/// Configuration parameters for a UAV propeller.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellerConfig {
    pub diameter_m: f64,
    pub ct: f64,
    pub cp: f64,
}

/// Operating state for propeller performance estimation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellerState {
    pub rpm: f64,
    pub airspeed_mps: f64,
    pub air_density_kg_m3: f64,
}

/// Estimated propeller propulsion metrics.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellerEstimate {
    pub advance_ratio: f64,
    pub thrust_n: f64,
    pub shaft_power_w: f64,
    pub efficiency: f64,
}

/// Validation errors for propeller inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PropellerError {
    InvalidDiameter,
    InvalidRpm,
    InvalidAirDensity,
    InvalidAirspeed,
    InvalidCoefficients,
}

pub fn validate_inputs(c: &PropellerConfig, s: &PropellerState) -> Result<(), PropellerError> {
    if !c.diameter_m.is_finite() || c.diameter_m <= 0.0 {
        return Err(PropellerError::InvalidDiameter);
    }
    if !s.rpm.is_finite() || s.rpm <= 0.0 {
        return Err(PropellerError::InvalidRpm);
    }
    if !s.air_density_kg_m3.is_finite() || s.air_density_kg_m3 <= 0.0 {
        return Err(PropellerError::InvalidAirDensity);
    }
    if !s.airspeed_mps.is_finite() || s.airspeed_mps < 0.0 {
        return Err(PropellerError::InvalidAirspeed);
    }
    if !c.ct.is_finite() || !c.cp.is_finite() || c.ct < 0.0 || c.cp <= 0.0 {
        return Err(PropellerError::InvalidCoefficients);
    }
    Ok(())
}

/// Estimate advance ratio J, thrust (N), shaft power (W), and propulsive efficiency.
pub fn estimate_propeller_performance(
    config: &PropellerConfig,
    state: &PropellerState,
) -> Result<PropellerEstimate, PropellerError> {
    validate_inputs(config, state)?;
    let n_rps = state.rpm / 60.0;
    let d = config.diameter_m;
    let advance_ratio = state.airspeed_mps / (n_rps * d);
    let thrust_n = config.ct * state.air_density_kg_m3 * n_rps.powi(2) * d.powi(4);
    let shaft_power_w = config.cp * state.air_density_kg_m3 * n_rps.powi(3) * d.powi(5);
    let efficiency = if shaft_power_w > 0.0 {
        (thrust_n * state.airspeed_mps) / shaft_power_w
    } else {
        0.0
    };
    Ok(PropellerEstimate {
        advance_ratio,
        thrust_n,
        shaft_power_w,
        efficiency,
    })
}
