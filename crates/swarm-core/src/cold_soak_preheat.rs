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
