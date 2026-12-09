//! Tethered drone and UGV winch tension, catenary sag, and safety envelope primitives.

/// Errors returned by tether winch configuration and operation checks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TetherWinchError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    NegativeValue,
    MaxLengthExceeded { requested_m: f64, max_m: f64 },
    TensionLimitExceeded { tension_n: f64, max_n: f64 },
}

/// Classification of tether operating envelope checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnvelopeStatus {
    Safe,
    BelowMinAltitude,
    AboveMaxAltitude,
    HorizontalRadiusExceeded,
    InsufficientCable,
    GroundClearanceViolation,
    TensionExceeded,
}

/// Physical and safety configuration for a tethered UAV/UGV winch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TetherWinchConfig {
    pub max_length_m: f64,
    pub min_altitude_m: f64,
    pub max_altitude_m: f64,
    pub max_horizontal_radius_m: f64,
    pub cable_linear_mass_kg_per_m: f64,
    pub cable_diameter_m: f64,
    pub max_tension_n: f64,
    pub min_ground_clearance_m: f64,
}

/// Result of evaluating cable tension, catenary sag, and spatial envelope.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TetherEvaluation {
    pub span_m: f64,
    pub tension_n: f64,
    pub catenary_sag_m: f64,
    pub lowest_cable_z_m: f64,
    pub status: EnvelopeStatus,
    pub is_safe: bool,
}

impl Default for TetherWinchConfig {
    fn default() -> Self {
        Self {
            max_length_m: 120.0,
            min_altitude_m: 3.0,
            max_altitude_m: 100.0,
            max_horizontal_radius_m: 60.0,
            cable_linear_mass_kg_per_m: 0.045,
            cable_diameter_m: 0.006,
            max_tension_n: 450.0,
            min_ground_clearance_m: 1.5,
        }
    }
}

impl TetherWinchConfig {
    /// Validates physical bounds and finite configuration values.
    pub fn validate(&self) -> Result<(), TetherWinchError> {
        let positive = [
            self.max_length_m,
            self.min_altitude_m,
            self.max_altitude_m,
            self.max_horizontal_radius_m,
            self.cable_linear_mass_kg_per_m,
            self.cable_diameter_m,
            self.max_tension_n,
        ];
        if positive.iter().any(|v| !v.is_finite() || *v <= 0.0)
            || !self.min_ground_clearance_m.is_finite()
            || self.min_ground_clearance_m < 0.0
        {
            return Err(TetherWinchError::InvalidConfig(
                "non-finite or non-positive bound",
            ));
        }
        if self.min_altitude_m >= self.max_altitude_m {
            return Err(TetherWinchError::InvalidConfig(
                "min_altitude_m must be < max_altitude_m",
            ));
        }
        if self.max_altitude_m > self.max_length_m {
            return Err(TetherWinchError::InvalidConfig(
                "max_altitude_m exceeds max_length_m",
            ));
        }
        Ok(())
    }
}

const GRAVITY_MPS2: f64 = 9.80665;
const AIR_DENSITY_KG_M3: f64 = 1.225;
const CABLE_DRAG_COEFF: f64 = 1.1;

fn cable_wind_load_per_m(config: &TetherWinchConfig, wind_speed_mps: f64) -> f64 {
    0.5 * AIR_DENSITY_KG_M3
        * wind_speed_mps
        * wind_speed_mps
        * CABLE_DRAG_COEFF
        * config.cable_diameter_m
}

/// Estimates winch cable tension (N) from base pull, cable weight, and wind drag.
pub fn estimate_tension_n(
    config: &TetherWinchConfig,
    deployed_m: f64,
    base_pull_n: f64,
    wind_speed_mps: f64,
) -> Result<f64, TetherWinchError> {
    config.validate()?;
    if [deployed_m, base_pull_n, wind_speed_mps]
        .iter()
        .any(|v| !v.is_finite())
    {
        return Err(TetherWinchError::NonFiniteInput);
    }
    if deployed_m < 0.0 || base_pull_n < 0.0 || wind_speed_mps < 0.0 {
        return Err(TetherWinchError::NegativeValue);
    }
    let cable_weight_n = config.cable_linear_mass_kg_per_m * deployed_m * GRAVITY_MPS2;
    let wind_drag_n = cable_wind_load_per_m(config, wind_speed_mps) * deployed_m;
    Ok((base_pull_n + cable_weight_n).hypot(wind_drag_n))
}

/// Estimates mid-span catenary sag (m) due to cable mass, wind load, and excess payout.
pub fn estimate_catenary_sag_m(
    config: &TetherWinchConfig,
    span_m: f64,
    deployed_m: f64,
    tension_n: f64,
    wind_speed_mps: f64,
) -> Result<f64, TetherWinchError> {
    config.validate()?;
    if [span_m, deployed_m, tension_n, wind_speed_mps]
        .iter()
        .any(|v| !v.is_finite())
    {
        return Err(TetherWinchError::NonFiniteInput);
    }
    if span_m < 0.0 || deployed_m < 0.0 || tension_n < 0.0 || wind_speed_mps < 0.0 {
        return Err(TetherWinchError::NegativeValue);
    }
    let w_eff = (config.cable_linear_mass_kg_per_m * GRAVITY_MPS2)
        .hypot(cable_wind_load_per_m(config, wind_speed_mps));
    let load_sag = if tension_n > 1e-6 {
        (w_eff * span_m * span_m) / (8.0 * tension_n)
    } else {
        0.5 * deployed_m
    };
    let excess_sag = if deployed_m > span_m {
        (0.375 * span_m * (deployed_m - span_m)).sqrt()
    } else {
        0.0
    };
    Ok(load_sag + excess_sag)
}

/// Evaluates tether tension, catenary sag, and spatial safety envelope.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_tether_envelope(
    config: &TetherWinchConfig,
    anchor_z_m: f64,
    vehicle_dx_m: f64,
    vehicle_dy_m: f64,
    vehicle_z_m: f64,
    deployed_m: f64,
    base_pull_n: f64,
    wind_speed_mps: f64,
) -> Result<TetherEvaluation, TetherWinchError> {
    if [anchor_z_m, vehicle_dx_m, vehicle_dy_m, vehicle_z_m]
        .iter()
        .any(|v| !v.is_finite())
    {
        return Err(TetherWinchError::NonFiniteInput);
    }
    let horiz_m = vehicle_dx_m.hypot(vehicle_dy_m);
    let dz_m = vehicle_z_m - anchor_z_m;
    let span_m = horiz_m.hypot(dz_m);
    let tension_n = estimate_tension_n(config, deployed_m, base_pull_n, wind_speed_mps)?;
    let catenary_sag_m =
        estimate_catenary_sag_m(config, span_m, deployed_m, tension_n, wind_speed_mps)?;
    let (lowest_cable_z_m, has_interior_dip) = if catenary_sag_m > 0.0 {
        let s_star = 0.5 - dz_m / (8.0 * catenary_sag_m);
        if s_star > 0.0 && s_star < 1.0 {
            let z_min = anchor_z_m + dz_m * s_star - 4.0 * catenary_sag_m * s_star * (1.0 - s_star);
            (z_min, true)
        } else {
            (anchor_z_m.min(vehicle_z_m), false)
        }
    } else {
        (anchor_z_m.min(vehicle_z_m), false)
    };
    let status = if dz_m < config.min_altitude_m {
        EnvelopeStatus::BelowMinAltitude
    } else if dz_m > config.max_altitude_m {
        EnvelopeStatus::AboveMaxAltitude
    } else if horiz_m > config.max_horizontal_radius_m {
        EnvelopeStatus::HorizontalRadiusExceeded
    } else if deployed_m < span_m {
        EnvelopeStatus::InsufficientCable
    } else if tension_n > config.max_tension_n {
        EnvelopeStatus::TensionExceeded
    } else if has_interior_dip && lowest_cable_z_m < config.min_ground_clearance_m {
        EnvelopeStatus::GroundClearanceViolation
    } else {
        EnvelopeStatus::Safe
    };
    Ok(TetherEvaluation {
        span_m,
        tension_n,
        catenary_sag_m,
        lowest_cable_z_m,
        status,
        is_safe: status == EnvelopeStatus::Safe,
    })
}

/// Stateful winch controller enforcing cable length and tension limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TetherWinchController {
    config: TetherWinchConfig,
    deployed_m: f64,
}

impl TetherWinchController {
    /// Creates a new winch controller after validating configuration bounds.
    pub fn new(config: TetherWinchConfig) -> Result<Self, TetherWinchError> {
        config.validate()?;
        Ok(Self {
            config,
            deployed_m: 0.0,
        })
    }

    pub fn deployed_m(&self) -> f64 {
        self.deployed_m
    }

    pub fn config(&self) -> &TetherWinchConfig {
        &self.config
    }

    /// Adjusts deployed cable length while enforcing length and tension caps.
    pub fn set_deployed_length(
        &mut self,
        target_m: f64,
        base_pull_n: f64,
        wind_speed_mps: f64,
    ) -> Result<f64, TetherWinchError> {
        if !target_m.is_finite() {
            return Err(TetherWinchError::NonFiniteInput);
        }
        if target_m < 0.0 {
            return Err(TetherWinchError::NegativeValue);
        }
        if target_m > self.config.max_length_m {
            return Err(TetherWinchError::MaxLengthExceeded {
                requested_m: target_m,
                max_m: self.config.max_length_m,
            });
        }
        let tension_n = estimate_tension_n(&self.config, target_m, base_pull_n, wind_speed_mps)?;
        if tension_n > self.config.max_tension_n {
            return Err(TetherWinchError::TensionLimitExceeded {
                tension_n,
                max_n: self.config.max_tension_n,
            });
        }
        self.deployed_m = target_m;
        Ok(tension_n)
    }

    /// Evaluates the current deployed cable against a vehicle position.
    pub fn evaluate_vehicle(
        &self,
        anchor_z_m: f64,
        dx_m: f64,
        dy_m: f64,
        z_m: f64,
        base_pull_n: f64,
        wind_speed_mps: f64,
    ) -> Result<TetherEvaluation, TetherWinchError> {
        evaluate_tether_envelope(
            &self.config,
            anchor_z_m,
            dx_m,
            dy_m,
            z_m,
            self.deployed_m,
            base_pull_n,
            wind_speed_mps,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_config_validation_rejects_invalid_bounds() {
        let mut cfg = TetherWinchConfig::default();
        assert!(cfg.validate().is_ok());
        cfg.min_altitude_m = cfg.max_altitude_m;
        assert!(matches!(
            cfg.validate(),
            Err(TetherWinchError::InvalidConfig(_))
        ));
        cfg = TetherWinchConfig {
            max_altitude_m: 150.0,
            ..TetherWinchConfig::default()
        };
        assert!(matches!(
            cfg.validate(),
            Err(TetherWinchError::InvalidConfig(_))
        ));
        cfg = TetherWinchConfig {
            cable_diameter_m: 0.0,
            ..TetherWinchConfig::default()
        };
        assert!(matches!(
            cfg.validate(),
            Err(TetherWinchError::InvalidConfig(_))
        ));
    }

    #[test]
    fn test_tension_increases_with_wind_and_rejects_negative() {
        let cfg = TetherWinchConfig::default();
        let calm = estimate_tension_n(&cfg, 50.0, 20.0, 0.0).unwrap();
        let windy = estimate_tension_n(&cfg, 50.0, 20.0, 15.0).unwrap();
        assert!(windy > calm);
        assert_eq!(
            estimate_tension_n(&cfg, -1.0, 10.0, 0.0),
            Err(TetherWinchError::NegativeValue)
        );
        assert_eq!(
            estimate_tension_n(&cfg, 10.0, f64::NAN, 0.0),
            Err(TetherWinchError::NonFiniteInput)
        );
    }

    #[test]
    fn test_catenary_sag_grows_with_wind_and_slack() {
        let cfg = TetherWinchConfig::default();
        let taut_calm = estimate_catenary_sag_m(&cfg, 40.0, 40.0, 80.0, 0.0).unwrap();
        let taut_wind = estimate_catenary_sag_m(&cfg, 40.0, 40.0, 80.0, 18.0).unwrap();
        let slack = estimate_catenary_sag_m(&cfg, 40.0, 44.0, 80.0, 0.0).unwrap();
        assert!(taut_wind > taut_calm);
        assert!(slack > taut_calm);
    }

    #[test]
    fn test_envelope_safe_and_boundary_violations() {
        let cfg = TetherWinchConfig::default();
        let safe = evaluate_tether_envelope(&cfg, 0.5, 10.0, 0.0, 20.5, 23.0, 30.0, 5.0).unwrap();
        assert!(safe.is_safe);
        assert_eq!(safe.status, EnvelopeStatus::Safe);

        let low = evaluate_tether_envelope(&cfg, 0.5, 5.0, 0.0, 2.0, 10.0, 20.0, 0.0).unwrap();
        assert_eq!(low.status, EnvelopeStatus::BelowMinAltitude);

        let high = evaluate_tether_envelope(&cfg, 0.5, 0.0, 0.0, 105.0, 110.0, 20.0, 0.0).unwrap();
        assert_eq!(high.status, EnvelopeStatus::AboveMaxAltitude);

        let far = evaluate_tether_envelope(&cfg, 0.5, 65.0, 0.0, 20.5, 80.0, 20.0, 0.0).unwrap();
        assert_eq!(far.status, EnvelopeStatus::HorizontalRadiusExceeded);

        let short = evaluate_tether_envelope(&cfg, 0.5, 20.0, 0.0, 20.5, 25.0, 20.0, 0.0).unwrap();
        assert_eq!(short.status, EnvelopeStatus::InsufficientCable);

        let sag_hit = evaluate_tether_envelope(&cfg, 0.5, 20.0, 0.0, 4.0, 35.0, 15.0, 0.0).unwrap();
        assert_eq!(sag_hit.status, EnvelopeStatus::GroundClearanceViolation);
    }

    #[test]
    fn test_controller_enforces_length_and_tension_caps() {
        let cfg = TetherWinchConfig::default();
        let mut ctrl = TetherWinchController::new(cfg).unwrap();
        assert!(ctrl.set_deployed_length(23.0, 25.0, 6.0).is_ok());
        assert_eq!(ctrl.deployed_m(), 23.0);
        let eval = ctrl
            .evaluate_vehicle(0.5, 10.0, 0.0, 20.5, 25.0, 6.0)
            .unwrap();
        assert!(eval.is_safe);

        assert!(matches!(
            ctrl.set_deployed_length(150.0, 20.0, 0.0),
            Err(TetherWinchError::MaxLengthExceeded { .. })
        ));
        assert!(matches!(
            ctrl.set_deployed_length(30.0, 500.0, 0.0),
            Err(TetherWinchError::TensionLimitExceeded { .. })
        ));
    }

    #[test]
    fn test_inclined_slack_span_detects_ground_clearance_violation() {
        let cfg = TetherWinchConfig::default();
        let eval = evaluate_tether_envelope(&cfg, 2.0, 30.0, 0.0, 42.0, 64.0, 20.0, 0.0).unwrap();
        assert_eq!(eval.status, EnvelopeStatus::GroundClearanceViolation);
        assert!(!eval.is_safe);
        assert!(eval.lowest_cable_z_m < 0.0);
    }
}
