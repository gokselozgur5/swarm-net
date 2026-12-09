//! Sub-zero LiPo battery preheat duration, energy, and readiness estimator.

/// Physical configuration for a LiPo pack and its resistive preheat pad.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ColdSoakConfig {
    /// Battery pack mass in kilograms.
    pub pack_mass_kg: f64,
    /// Specific heat capacity in J/(kg*K) (LiPo ~ 1000.0).
    pub specific_heat_j_per_kg_k: f64,
    /// Heater electrical power in Watts.
    pub heater_power_w: f64,
    /// Thermal conductance to ambient in W/K.
    pub ambient_loss_w_per_k: f64,
    /// Minimum cell temperature required for takeoff in Celsius.
    pub target_temp_c: f64,
    /// Pack nominal energy capacity in Wh.
    pub pack_capacity_wh: f64,
}

impl Default for ColdSoakConfig {
    fn default() -> Self {
        Self {
            pack_mass_kg: 1.2,
            specific_heat_j_per_kg_k: 1000.0,
            heater_power_w: 35.0,
            ambient_loss_w_per_k: 0.45,
            target_temp_c: 15.0,
            pack_capacity_wh: 222.0,
        }
    }
}

/// Output of a cold-soak preheat estimation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PreheatEstimate {
    /// Estimated preheat duration in seconds.
    pub duration_s: f64,
    /// Heater energy consumed in Wh.
    pub energy_wh: f64,
    /// Fraction of pack capacity consumed (0.0 to 1.0).
    pub soc_cost_frac: f64,
    /// Whether the pack is already at or above target_temp_c.
    pub takeoff_ready: bool,
    /// Whether the heater can overcome ambient heat loss to reach target.
    pub reachable: bool,
}

fn unreachable_estimate() -> PreheatEstimate {
    PreheatEstimate {
        duration_s: 0.0,
        energy_wh: 0.0,
        soc_cost_frac: 0.0,
        takeoff_ready: false,
        reachable: false,
    }
}

/// Estimate preheat duration, energy cost, and takeoff readiness using a lumped-heat model.
pub fn estimate_preheat(
    pack_temp_c: f64,
    ambient_temp_c: f64,
    config: &ColdSoakConfig,
) -> PreheatEstimate {
    let valid = pack_temp_c.is_finite()
        && ambient_temp_c.is_finite()
        && config.pack_mass_kg.is_finite()
        && config.specific_heat_j_per_kg_k.is_finite()
        && config.heater_power_w.is_finite()
        && config.ambient_loss_w_per_k.is_finite()
        && config.target_temp_c.is_finite()
        && config.pack_capacity_wh.is_finite()
        && config.pack_mass_kg > 0.0
        && config.specific_heat_j_per_kg_k > 0.0
        && config.heater_power_w > 0.0
        && config.ambient_loss_w_per_k >= 0.0
        && config.pack_capacity_wh > 0.0;
    if !valid {
        return unreachable_estimate();
    }
    if pack_temp_c >= config.target_temp_c {
        return PreheatEstimate {
            duration_s: 0.0,
            energy_wh: 0.0,
            soc_cost_frac: 0.0,
            takeoff_ready: true,
            reachable: true,
        };
    }
    let thermal_cap_j_per_k = config.pack_mass_kg * config.specific_heat_j_per_kg_k;
    let duration_s = if config.ambient_loss_w_per_k == 0.0 {
        thermal_cap_j_per_k * (config.target_temp_c - pack_temp_c) / config.heater_power_w
    } else {
        let t_eq = ambient_temp_c + config.heater_power_w / config.ambient_loss_w_per_k;
        if t_eq <= config.target_temp_c {
            return unreachable_estimate();
        }
        let tau = thermal_cap_j_per_k / config.ambient_loss_w_per_k;
        tau * ((t_eq - pack_temp_c) / (t_eq - config.target_temp_c)).ln()
    };
    let energy_wh = (config.heater_power_w * duration_s) / 3600.0;
    let soc_cost_frac = (energy_wh / config.pack_capacity_wh).clamp(0.0, 1.0);
    PreheatEstimate {
        duration_s,
        energy_wh,
        soc_cost_frac,
        takeoff_ready: false,
        reachable: true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn already_warm_pack_is_takeoff_ready() {
        let cfg = ColdSoakConfig::default();
        let est = estimate_preheat(18.0, -10.0, &cfg);
        assert!(est.takeoff_ready);
        assert!(est.reachable);
        assert_eq!(est.duration_s, 0.0);
        assert_eq!(est.energy_wh, 0.0);
    }

    #[test]
    fn subzero_pack_estimates_positive_duration_and_energy() {
        let cfg = ColdSoakConfig::default();
        let est = estimate_preheat(-20.0, -20.0, &cfg);
        assert!(!est.takeoff_ready);
        assert!(est.reachable);
        assert!(est.duration_s > 1000.0 && est.duration_s < 2000.0);
        assert!((est.energy_wh - cfg.heater_power_w * est.duration_s / 3600.0).abs() < 1e-6);
        assert!(est.soc_cost_frac > 0.0 && est.soc_cost_frac < 1.0);
    }

    #[test]
    fn underpowered_heater_is_unreachable() {
        let cfg = ColdSoakConfig {
            heater_power_w: 5.0,
            ambient_loss_w_per_k: 1.0,
            ..Default::default()
        };
        let est = estimate_preheat(-20.0, -20.0, &cfg);
        assert!(!est.reachable);
        assert!(!est.takeoff_ready);
        assert_eq!(est.duration_s, 0.0);
    }

    #[test]
    fn invalid_inputs_return_unreachable() {
        let mut cfg = ColdSoakConfig::default();
        assert!(!estimate_preheat(f64::NAN, -10.0, &cfg).reachable);
        cfg.heater_power_w = 0.0;
        assert!(!estimate_preheat(-10.0, -10.0, &cfg).reachable);
    }
}
