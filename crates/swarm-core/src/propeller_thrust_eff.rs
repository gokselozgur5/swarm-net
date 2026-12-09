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

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_config() -> PropellerConfig {
        PropellerConfig {
            diameter_m: 0.5,
            ct: 0.1,
            cp: 0.05,
        }
    }

    #[test]
    fn test_nominal_cruise_estimate() {
        let state = PropellerState {
            rpm: 6000.0,
            airspeed_mps: 25.0,
            air_density_kg_m3: 1.225,
        };
        let est = estimate_propeller_performance(&sample_config(), &state).unwrap();
        assert!((est.advance_ratio - 0.5).abs() < 1e-9);
        assert!((est.thrust_n - 76.5625).abs() < 1e-6);
        assert!((est.shaft_power_w - 1914.0625).abs() < 1e-5);
        assert!((est.efficiency - 1.0).abs() < 1e-9);
    }

    #[test]
    fn test_static_hover_zero_airspeed() {
        let state = PropellerState {
            rpm: 3000.0,
            airspeed_mps: 0.0,
            air_density_kg_m3: 1.225,
        };
        let est = estimate_propeller_performance(&sample_config(), &state).unwrap();
        assert_eq!(est.advance_ratio, 0.0);
        assert_eq!(est.efficiency, 0.0);
        assert!(est.thrust_n > 0.0);
    }

    #[test]
    fn test_invalid_inputs_rejected() {
        let cfg = sample_config();
        let bad_rpm = PropellerState {
            rpm: 0.0,
            airspeed_mps: 10.0,
            air_density_kg_m3: 1.225,
        };
        assert_eq!(
            estimate_propeller_performance(&cfg, &bad_rpm),
            Err(PropellerError::InvalidRpm)
        );
        let nan_rho = PropellerState {
            rpm: 3000.0,
            airspeed_mps: 10.0,
            air_density_kg_m3: f64::NAN,
        };
        assert_eq!(
            estimate_propeller_performance(&cfg, &nan_rho),
            Err(PropellerError::InvalidAirDensity)
        );
        let inf_d = PropellerConfig {
            diameter_m: f64::INFINITY,
            ..cfg
        };
        let ok_state = PropellerState {
            rpm: 3000.0,
            airspeed_mps: 10.0,
            air_density_kg_m3: 1.225,
        };
        assert_eq!(
            estimate_propeller_performance(&inf_d, &ok_state),
            Err(PropellerError::InvalidDiameter)
        );
    }
}
