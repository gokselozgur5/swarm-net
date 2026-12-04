//! Lightweight RC battery thermal model for UAV power management.

/// Thermal alert classification for battery cells.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalAlert {
    /// Temperature is within nominal operating bounds.
    Nominal,
    /// Temperature exceeds warning threshold; derating active.
    Warning,
    /// Temperature exceeds critical threshold; immediate landing required.
    Critical,
}

/// Configuration parameters for the RC battery thermal model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryThermalConfig {
    /// Internal cell resistance in Ohms.
    pub internal_resistance_ohm: f64,
    /// Thermal capacitance in Joules per Kelvin.
    pub thermal_capacitance_j_k: f64,
    /// Thermal resistance to ambient in Kelvin per Watt.
    pub thermal_resistance_k_w: f64,
    /// Warning temperature threshold in Celsius.
    pub warn_temp_c: f64,
    /// Critical temperature threshold in Celsius.
    pub critical_temp_c: f64,
}

impl Default for BatteryThermalConfig {
    fn default() -> Self {
        Self {
            internal_resistance_ohm: 0.025,
            thermal_capacitance_j_k: 450.0,
            thermal_resistance_k_w: 3.5,
            warn_temp_c: 50.0,
            critical_temp_c: 65.0,
        }
    }
}
