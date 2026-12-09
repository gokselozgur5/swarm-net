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
    /// Temperature reading is missing or not finite.
    Invalid,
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

/// Advances battery cell temperature by one RC thermal step.
///
/// Computes Joule heating (`I^2 * R`) minus convective cooling to ambient,
/// integrated over `dt_s` seconds.
pub fn step_thermal(
    temp_c: f64,
    ambient_c: f64,
    current_a: f64,
    dt_s: f64,
    cfg: &BatteryThermalConfig,
) -> f64 {
    if !temp_c.is_finite()
        || !ambient_c.is_finite()
        || !current_a.is_finite()
        || !dt_s.is_finite()
        || dt_s <= 0.0
        || cfg.thermal_capacitance_j_k <= 0.0
        || cfg.thermal_resistance_k_w <= 0.0
    {
        return temp_c;
    }
    let joule_heat_w = current_a * current_a * cfg.internal_resistance_ohm;
    let cooling_w = (temp_c - ambient_c) / cfg.thermal_resistance_k_w;
    let d_temp = ((joule_heat_w - cooling_w) / cfg.thermal_capacitance_j_k) * dt_s;
    temp_c + d_temp
}

/// Computes the power derating factor in `[0.0, 1.0]` based on cell temperature.
///
/// Returns `1.0` below `warn_temp_c`, `0.0` at or above `critical_temp_c`,
/// and linearly interpolates in between. Non-finite readings return zero.
pub fn derating_factor(temp_c: f64, cfg: &BatteryThermalConfig) -> f64 {
    if !temp_c.is_finite() {
        return 0.0;
    }
    if temp_c <= cfg.warn_temp_c {
        return 1.0;
    }
    if temp_c >= cfg.critical_temp_c || cfg.critical_temp_c <= cfg.warn_temp_c {
        return 0.0;
    }
    let span = cfg.critical_temp_c - cfg.warn_temp_c;
    ((cfg.critical_temp_c - temp_c) / span).clamp(0.0, 1.0)
}

/// Classifies the current battery temperature into a [`ThermalAlert`] state.
pub fn classify_alert(temp_c: f64, cfg: &BatteryThermalConfig) -> ThermalAlert {
    if !temp_c.is_finite() {
        return ThermalAlert::Invalid;
    }
    if temp_c >= cfg.critical_temp_c {
        ThermalAlert::Critical
    } else if temp_c >= cfg.warn_temp_c {
        ThermalAlert::Warning
    } else {
        ThermalAlert::Nominal
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_rc_step_heats_and_cools() {
        let cfg = BatteryThermalConfig::default();
        let heated = step_thermal(25.0, 25.0, 40.0, 1.0, &cfg);
        assert!(heated > 25.0);
        let cooled = step_thermal(50.0, 25.0, 0.0, 1.0, &cfg);
        assert!(cooled < 50.0);
        assert_eq!(step_thermal(30.0, 25.0, 10.0, 0.0, &cfg), 30.0);
    }

    #[test]
    fn invalid_temperature_allows_no_power() {
        let cfg = BatteryThermalConfig::default();
        for temp in [f64::NAN, f64::NEG_INFINITY, f64::INFINITY] {
            assert_eq!(derating_factor(temp, &cfg), 0.0);
        }
    }

    #[test]
    fn test_derating_and_alerts() {
        let cfg = BatteryThermalConfig::default();
        assert_eq!(derating_factor(40.0, &cfg), 1.0);
        assert_eq!(derating_factor(65.0, &cfg), 0.0);
        assert!((derating_factor(57.5, &cfg) - 0.5).abs() < 1e-6);

        assert_eq!(classify_alert(49.9, &cfg), ThermalAlert::Nominal);
        assert_eq!(classify_alert(50.0, &cfg), ThermalAlert::Warning);
        assert_eq!(classify_alert(65.0, &cfg), ThermalAlert::Critical);
    }

    #[test]
    fn test_classify_alert_missing_reading() {
        let cfg = BatteryThermalConfig::default();
        assert_eq!(classify_alert(49.9, &cfg), ThermalAlert::Nominal);
        assert_eq!(classify_alert(f64::NAN, &cfg), ThermalAlert::Invalid);
    }

    #[test]
    fn test_step_thermal_ignores_non_finite_inputs() {
        let cfg = BatteryThermalConfig::default();
        assert_eq!(step_thermal(25.0, f64::NAN, 10.0, 1.0, &cfg), 25.0);
        assert_eq!(step_thermal(25.0, 25.0, f64::NAN, 1.0, &cfg), 25.0);
        assert_eq!(step_thermal(25.0, 25.0, 10.0, f64::NAN, &cfg), 25.0);
        assert_eq!(step_thermal(25.0, 25.0, 10.0, f64::INFINITY, &cfg), 25.0);
    }
}
