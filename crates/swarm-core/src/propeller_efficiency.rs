//! Altitude density-corrected propeller thrust, power, and endurance estimator.

#[derive(Debug, Clone, PartialEq)]
pub enum PropellerError {
    InvalidMass,
    InvalidRotorCount,
    InvalidDiskArea,
    InvalidEfficiency,
    InvalidPowerLimit,
    InvalidBatteryEnergy,
    InvalidDragArea,
    InvalidSpeed,
    InvalidAltitude,
    InsufficientThrust,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellerConfig {
    pub mass_kg: f64,
    pub rotor_count: usize,
    pub disk_area_per_rotor_m2: f64,
    pub figure_of_merit: f64,
    pub propulsive_efficiency: f64,
    pub max_shaft_power_w: f64,
    pub sea_level_max_thrust_n: f64,
    pub equivalent_flat_plate_area_m2: f64,
    pub avionics_power_w: f64,
    pub usable_battery_wh: f64,
}

impl PropellerConfig {
    pub fn validate(&self) -> Result<(), PropellerError> {
        let pos = |v: f64| v.is_finite() && v > 0.0;
        let nonneg = |v: f64| v.is_finite() && v >= 0.0;
        let unit = |v: f64| pos(v) && v <= 1.0;
        if !pos(self.mass_kg) {
            return Err(PropellerError::InvalidMass);
        }
        if self.rotor_count == 0 {
            return Err(PropellerError::InvalidRotorCount);
        }
        if !pos(self.disk_area_per_rotor_m2) {
            return Err(PropellerError::InvalidDiskArea);
        }
        if !unit(self.figure_of_merit) || !unit(self.propulsive_efficiency) {
            return Err(PropellerError::InvalidEfficiency);
        }
        if !pos(self.max_shaft_power_w)
            || !pos(self.sea_level_max_thrust_n)
            || !nonneg(self.avionics_power_w)
        {
            return Err(PropellerError::InvalidPowerLimit);
        }
        if !pos(self.usable_battery_wh) {
            return Err(PropellerError::InvalidBatteryEnergy);
        }
        if !nonneg(self.equivalent_flat_plate_area_m2) {
            return Err(PropellerError::InvalidDragArea);
        }
        Ok(())
    }
}

pub const SEA_LEVEL_DENSITY_KG_M3: f64 = 1.225;
pub const SEA_LEVEL_PRESSURE_PA: f64 = 101_325.0;
pub const SEA_LEVEL_TEMP_K: f64 = 288.15;
pub const LAPSE_RATE_K_PER_M: f64 = 0.0065;
pub const TROPOPAUSE_ALT_M: f64 = 11_000.0;
pub const TROPOPAUSE_TEMP_K: f64 = 216.65;
pub const GAS_CONSTANT_AIR: f64 = 287.05287;
pub const GRAVITY_MPS2: f64 = 9.80665;

pub fn isa_air_density_kg_m3(
    altitude_m: f64,
    isa_temp_offset_c: f64,
) -> Result<f64, PropellerError> {
    if !altitude_m.is_finite()
        || !isa_temp_offset_c.is_finite()
        || !(-500.0..=20_000.0).contains(&altitude_m)
    {
        return Err(PropellerError::InvalidAltitude);
    }
    let exponent = GRAVITY_MPS2 / (GAS_CONSTANT_AIR * LAPSE_RATE_K_PER_M);
    let (base_temp_k, pressure_pa) = if altitude_m <= TROPOPAUSE_ALT_M {
        let t = SEA_LEVEL_TEMP_K - LAPSE_RATE_K_PER_M * altitude_m;
        (
            t,
            SEA_LEVEL_PRESSURE_PA * (t / SEA_LEVEL_TEMP_K).powf(exponent),
        )
    } else {
        let p_trop = SEA_LEVEL_PRESSURE_PA * (TROPOPAUSE_TEMP_K / SEA_LEVEL_TEMP_K).powf(exponent);
        let p = p_trop
            * (-GRAVITY_MPS2 * (altitude_m - TROPOPAUSE_ALT_M)
                / (GAS_CONSTANT_AIR * TROPOPAUSE_TEMP_K))
                .exp();
        (TROPOPAUSE_TEMP_K, p)
    };
    let actual_temp_k = base_temp_k + isa_temp_offset_c;
    if actual_temp_k <= 50.0 {
        return Err(PropellerError::InvalidAltitude);
    }
    Ok(pressure_pa / (GAS_CONSTANT_AIR * actual_temp_k))
}

pub fn density_ratio_sigma(altitude_m: f64, isa_temp_offset_c: f64) -> Result<f64, PropellerError> {
    Ok(isa_air_density_kg_m3(altitude_m, isa_temp_offset_c)? / SEA_LEVEL_DENSITY_KG_M3)
}

pub fn max_available_thrust_n(config: &PropellerConfig, sigma: f64) -> Result<f64, PropellerError> {
    config.validate()?;
    if !sigma.is_finite() || sigma <= 0.0 {
        return Err(PropellerError::InvalidAltitude);
    }
    Ok(config.sea_level_max_thrust_n * sigma)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlightPerformanceEstimate {
    pub air_density_kg_m3: f64,
    pub density_ratio: f64,
    pub available_thrust_n: f64,
    pub thrust_to_weight: f64,
    pub required_shaft_power_w: f64,
    pub total_power_w: f64,
    pub endurance_min: f64,
    pub range_km: f64,
}

pub fn hover_shaft_power_w(config: &PropellerConfig, rho: f64) -> Result<f64, PropellerError> {
    cruise_shaft_power_w(config, rho, 0.0)
}

pub fn cruise_shaft_power_w(
    config: &PropellerConfig,
    rho: f64,
    airspeed_mps: f64,
) -> Result<f64, PropellerError> {
    config.validate()?;
    if !rho.is_finite() || rho <= 0.0 {
        return Err(PropellerError::InvalidAltitude);
    }
    if !airspeed_mps.is_finite() || airspeed_mps < 0.0 {
        return Err(PropellerError::InvalidSpeed);
    }
    let weight_n = config.mass_kg * GRAVITY_MPS2;
    let total_disk_area = config.rotor_count as f64 * config.disk_area_per_rotor_m2;
    let vi_hover_sq = weight_n / (2.0 * rho * total_disk_area);
    let v_sq = airspeed_mps * airspeed_mps;
    let vi_sq = (2.0 * vi_hover_sq * vi_hover_sq) / (v_sq.hypot(2.0 * vi_hover_sq) + v_sq);
    let induced_w = weight_n * vi_sq.sqrt();
    let parasitic_w = 0.5 * rho * config.equivalent_flat_plate_area_m2 * airspeed_mps.powi(3);
    Ok((induced_w / config.figure_of_merit) + (parasitic_w / config.propulsive_efficiency))
}

pub fn estimate_performance(
    config: &PropellerConfig,
    altitude_m: f64,
    isa_temp_offset_c: f64,
    airspeed_mps: f64,
) -> Result<FlightPerformanceEstimate, PropellerError> {
    let rho = isa_air_density_kg_m3(altitude_m, isa_temp_offset_c)?;
    let sigma = rho / SEA_LEVEL_DENSITY_KG_M3;
    let available_thrust_n = max_available_thrust_n(config, sigma)?;
    let required_shaft_power_w = cruise_shaft_power_w(config, rho, airspeed_mps)?;
    let total_power_w = required_shaft_power_w + config.avionics_power_w;
    let endurance_min = (config.usable_battery_wh / total_power_w) * 60.0;
    Ok(FlightPerformanceEstimate {
        air_density_kg_m3: rho,
        density_ratio: sigma,
        available_thrust_n,
        thrust_to_weight: available_thrust_n / (config.mass_kg * GRAVITY_MPS2),
        required_shaft_power_w,
        total_power_w,
        endurance_min,
        range_km: (airspeed_mps * endurance_min * 60.0) / 1000.0,
    })
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ServiceCeilingReport {
    pub service_ceiling_m: f64,
    pub density_at_ceiling_kg_m3: f64,
    pub power_margin_w: f64,
    pub thrust_to_weight_at_ceiling: f64,
}

pub fn solve_service_ceiling(
    config: &PropellerConfig,
    isa_temp_offset_c: f64,
    min_thrust_to_weight: f64,
    airspeed_mps: f64,
) -> Result<ServiceCeilingReport, PropellerError> {
    if !min_thrust_to_weight.is_finite() || min_thrust_to_weight < 1.0 {
        return Err(PropellerError::InsufficientThrust);
    }
    let is_feasible = |alt: f64| -> Result<bool, PropellerError> {
        let e = estimate_performance(config, alt, isa_temp_offset_c, airspeed_mps)?;
        Ok(e.thrust_to_weight >= min_thrust_to_weight
            && e.required_shaft_power_w <= config.max_shaft_power_w)
    };
    if !is_feasible(0.0)? {
        return Err(PropellerError::InsufficientThrust);
    }
    let (mut lo, mut hi) = (0.0_f64, 20_000.0_f64);
    if is_feasible(hi)? {
        lo = hi;
    } else {
        for _ in 0..48 {
            let mid = 0.5 * (lo + hi);
            if is_feasible(mid)? {
                lo = mid;
            } else {
                hi = mid;
            }
        }
    }
    let est = estimate_performance(config, lo, isa_temp_offset_c, airspeed_mps)?;
    Ok(ServiceCeilingReport {
        service_ceiling_m: lo,
        density_at_ceiling_kg_m3: est.air_density_kg_m3,
        power_margin_w: config.max_shaft_power_w - est.required_shaft_power_w,
        thrust_to_weight_at_ceiling: est.thrust_to_weight,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quad_config() -> PropellerConfig {
        PropellerConfig {
            mass_kg: 2.5,
            rotor_count: 4,
            disk_area_per_rotor_m2: 0.08,
            figure_of_merit: 0.72,
            propulsive_efficiency: 0.78,
            max_shaft_power_w: 900.0,
            sea_level_max_thrust_n: 55.0,
            equivalent_flat_plate_area_m2: 0.04,
            avionics_power_w: 25.0,
            usable_battery_wh: 220.0,
        }
    }

    #[test]
    fn isa_density_matches_standard_and_decreases_with_altitude() {
        let sl = isa_air_density_kg_m3(0.0, 0.0).unwrap();
        let mid = isa_air_density_kg_m3(5_000.0, 0.0).unwrap();
        let strat = isa_air_density_kg_m3(12_000.0, 0.0).unwrap();
        let hot = isa_air_density_kg_m3(0.0, 20.0).unwrap();
        assert!((sl - 1.225).abs() < 1e-3);
        assert!(mid < sl && strat < mid && hot < sl);
        assert_eq!(
            isa_air_density_kg_m3(25_000.0, 0.0),
            Err(PropellerError::InvalidAltitude)
        );
    }

    #[test]
    fn hover_and_cruise_power_scale_with_density_and_speed() {
        let cfg = quad_config();
        let sl = estimate_performance(&cfg, 0.0, 0.0, 0.0).unwrap();
        let high = estimate_performance(&cfg, 4_000.0, 0.0, 0.0).unwrap();
        let cruise = estimate_performance(&cfg, 0.0, 0.0, 12.0).unwrap();
        assert!(
            (sl.required_shaft_power_w - hover_shaft_power_w(&cfg, sl.air_density_kg_m3).unwrap())
                .abs()
                < 1e-9
        );
        assert!(high.required_shaft_power_w > sl.required_shaft_power_w);
        assert!(high.endurance_min < sl.endurance_min);
        assert!(cruise.range_km > 0.0 && cruise.available_thrust_n > 0.0);
    }

    #[test]
    fn service_ceiling_drops_on_hot_day_or_heavy_payload() {
        let std_cfg = quad_config();
        let heavy_cfg = PropellerConfig {
            mass_kg: 3.4,
            ..std_cfg
        };
        let std_ceil = solve_service_ceiling(&std_cfg, 0.0, 1.3, 0.0).unwrap();
        let hot_ceil = solve_service_ceiling(&std_cfg, 20.0, 1.3, 0.0).unwrap();
        let heavy_ceil = solve_service_ceiling(&heavy_cfg, 0.0, 1.3, 0.0).unwrap();
        assert!(std_ceil.service_ceiling_m > 1_000.0);
        assert!(hot_ceil.service_ceiling_m < std_ceil.service_ceiling_m);
        assert!(heavy_ceil.service_ceiling_m < std_ceil.service_ceiling_m);
        assert!(std_ceil.thrust_to_weight_at_ceiling >= 1.3 - 1e-6);
    }

    #[test]
    fn validation_and_insufficient_thrust_guards_reject_bad_inputs() {
        let bad_cfg = PropellerConfig {
            rotor_count: 0,
            ..quad_config()
        };
        assert_eq!(bad_cfg.validate(), Err(PropellerError::InvalidRotorCount));
        let weak_cfg = PropellerConfig {
            sea_level_max_thrust_n: 20.0,
            ..quad_config()
        };
        assert_eq!(
            solve_service_ceiling(&weak_cfg, 0.0, 1.2, 0.0),
            Err(PropellerError::InsufficientThrust)
        );
        assert_eq!(
            cruise_shaft_power_w(&quad_config(), 1.225, -1.0),
            Err(PropellerError::InvalidSpeed)
        );
    }

    #[test]
    fn cruise_induced_power_matches_glauert_momentum_solution() {
        let cfg = PropellerConfig {
            figure_of_merit: 1.0,
            equivalent_flat_plate_area_m2: 0.0,
            ..quad_config()
        };
        let rho = SEA_LEVEL_DENSITY_KG_M3;
        let weight_n = cfg.mass_kg * GRAVITY_MPS2;
        let area = cfg.rotor_count as f64 * cfg.disk_area_per_rotor_m2;
        let vh_sq = weight_n / (2.0 * rho * area);
        for &v in &[0.0, 3.0, 5.592, 8.0, 12.0, 30.0] {
            let p_w = cruise_shaft_power_w(&cfg, rho, v).unwrap();
            let vi = p_w / weight_n;
            let residual = (vi * v.hypot(vi) - vh_sq).abs();
            assert!(residual < 1e-9, "v={v}: vi={vi}, residual={residual}");
        }
    }
}
