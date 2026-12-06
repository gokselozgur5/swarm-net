//! RF link budget, Fresnel zone clearance, and thermal noise primitives.

use std::f64::consts::PI;

/// Speed of light in vacuum in meters per second.
pub const SPEED_OF_LIGHT_MPS: f64 = 299_792_458.0;
/// Exact SI Boltzmann constant in Joules per Kelvin.
pub const BOLTZMANN_J_PER_K: f64 = 1.380_649e-23;
/// IEEE standard reference noise temperature in Kelvin.
pub const DEFAULT_TEMP_K: f64 = 290.0;
/// Standard minimum first-Fresnel clearance ratio (60%).
pub const DEFAULT_FRESNEL_CLEARANCE_RATIO: f64 = 0.60;

/// Errors returned by RF link budget and Fresnel clearance routines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkBudgetError {
    NonFiniteInput,
    InvalidDistance,
    InvalidFrequency,
    InvalidBandwidth,
    InvalidTemperature,
    InvalidFresnelZone,
    InvalidConfig(&'static str),
}

/// Overall operational viability classification for an RF link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkStatus {
    Nominal,
    Marginal,
    Obstructed,
    Unviable,
}

/// First-Fresnel zone clearance evaluation at an obstacle offset.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FresnelAssessment {
    pub zone_n: u8,
    pub radius_m: f64,
    pub required_clearance_m: f64,
    pub actual_clearance_m: f64,
    pub clearance_ratio: f64,
    pub passes_60_percent: bool,
}

/// Full RF transceiver and propagation configuration for link budget evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkBudgetConfig {
    pub tx_power_dbm: f64,
    pub tx_antenna_gain_dbi: f64,
    pub tx_cable_loss_db: f64,
    pub rx_antenna_gain_dbi: f64,
    pub rx_cable_loss_db: f64,
    pub extra_loss_db: f64,
    pub freq_hz: f64,
    pub bandwidth_hz: f64,
    pub temp_k: f64,
    pub rx_noise_figure_db: f64,
    pub required_snr_db: f64,
    pub rx_sensitivity_dbm: Option<f64>,
    pub min_fresnel_ratio: f64,
    pub marginal_fade_db: f64,
}

/// Obstacle position and vertical line-of-sight clearance along a link path.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ObstacleGeometry {
    pub d1_m: f64,
    pub clearance_m: f64,
}

/// Complete RF link budget, thermal noise, SNR, and Fresnel evaluation report.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkBudgetReport {
    pub distance_m: f64,
    pub eirp_dbm: f64,
    pub fspl_db: f64,
    pub total_path_loss_db: f64,
    pub rx_power_dbm: f64,
    pub noise_floor_dbm: f64,
    pub snr_db: f64,
    pub snr_margin_db: f64,
    pub sensitivity_margin_db: Option<f64>,
    pub fade_margin_db: f64,
    pub fresnel: Option<FresnelAssessment>,
    pub viable: bool,
    pub status: LinkStatus,
}

impl Default for LinkBudgetConfig {
    fn default() -> Self {
        Self {
            tx_power_dbm: 20.0,
            tx_antenna_gain_dbi: 2.15,
            tx_cable_loss_db: 0.5,
            rx_antenna_gain_dbi: 2.15,
            rx_cable_loss_db: 0.5,
            extra_loss_db: 0.0,
            freq_hz: 915_000_000.0,
            bandwidth_hz: 125_000.0,
            temp_k: DEFAULT_TEMP_K,
            rx_noise_figure_db: 6.0,
            required_snr_db: -10.0,
            rx_sensitivity_dbm: Some(-125.0),
            min_fresnel_ratio: DEFAULT_FRESNEL_CLEARANCE_RATIO,
            marginal_fade_db: 6.0,
        }
    }
}

impl LinkBudgetConfig {
    /// Validates transceiver, thermal noise, and Fresnel clearance thresholds.
    pub fn validate(&self) -> Result<(), LinkBudgetError> {
        let vals = [
            self.tx_power_dbm,
            self.tx_antenna_gain_dbi,
            self.tx_cable_loss_db,
            self.rx_antenna_gain_dbi,
            self.rx_cable_loss_db,
            self.extra_loss_db,
            self.freq_hz,
            self.bandwidth_hz,
            self.temp_k,
            self.rx_noise_figure_db,
            self.required_snr_db,
            self.min_fresnel_ratio,
            self.marginal_fade_db,
        ];
        if vals.iter().any(|v| !v.is_finite())
            || self.rx_sensitivity_dbm.is_some_and(|s| !s.is_finite())
        {
            return Err(LinkBudgetError::NonFiniteInput);
        }
        if self.freq_hz <= 0.0 {
            return Err(LinkBudgetError::InvalidFrequency);
        }
        if self.bandwidth_hz <= 0.0 {
            return Err(LinkBudgetError::InvalidBandwidth);
        }
        if self.temp_k <= 0.0 {
            return Err(LinkBudgetError::InvalidTemperature);
        }
        if self.tx_cable_loss_db < 0.0 || self.rx_cable_loss_db < 0.0 || self.extra_loss_db < 0.0 {
            return Err(LinkBudgetError::InvalidConfig("losses must be >= 0"));
        }
        if self.rx_noise_figure_db < 0.0 || self.marginal_fade_db < 0.0 {
            return Err(LinkBudgetError::InvalidConfig(
                "noise figure and marginal fade must be >= 0",
            ));
        }
        if !(0.0 < self.min_fresnel_ratio && self.min_fresnel_ratio <= 1.0) {
            return Err(LinkBudgetError::InvalidConfig(
                "min_fresnel_ratio must be in (0, 1]",
            ));
        }
        Ok(())
    }
}

/// Computes exact Free-Space Path Loss (FSPL) in dB from distance (m) and frequency (Hz).
pub fn compute_fspl_db(distance_m: f64, freq_hz: f64) -> Result<f64, LinkBudgetError> {
    if !distance_m.is_finite() || !freq_hz.is_finite() {
        return Err(LinkBudgetError::NonFiniteInput);
    }
    if distance_m <= 0.0 {
        return Err(LinkBudgetError::InvalidDistance);
    }
    if freq_hz <= 0.0 {
        return Err(LinkBudgetError::InvalidFrequency);
    }
    Ok(20.0 * (4.0 * PI * distance_m * freq_hz / SPEED_OF_LIGHT_MPS).log10())
}

/// Computes Effective Isotropic Radiated Power (EIRP) in dBm.
pub fn compute_eirp_dbm(
    tx_power_dbm: f64,
    tx_gain_dbi: f64,
    tx_loss_db: f64,
) -> Result<f64, LinkBudgetError> {
    if !tx_power_dbm.is_finite() || !tx_gain_dbi.is_finite() || !tx_loss_db.is_finite() {
        return Err(LinkBudgetError::NonFiniteInput);
    }
    if tx_loss_db < 0.0 {
        return Err(LinkBudgetError::InvalidConfig("tx_loss_db must be >= 0"));
    }
    Ok(tx_power_dbm + tx_gain_dbi - tx_loss_db)
}

/// Computes receiver thermal noise floor in dBm: `10*log10(k_B * T * B * 1000) + NF`.
pub fn compute_thermal_noise_dbm(
    bandwidth_hz: f64,
    temp_k: f64,
    noise_figure_db: f64,
) -> Result<f64, LinkBudgetError> {
    if !bandwidth_hz.is_finite() || !temp_k.is_finite() || !noise_figure_db.is_finite() {
        return Err(LinkBudgetError::NonFiniteInput);
    }
    if bandwidth_hz <= 0.0 {
        return Err(LinkBudgetError::InvalidBandwidth);
    }
    if temp_k <= 0.0 {
        return Err(LinkBudgetError::InvalidTemperature);
    }
    if noise_figure_db < 0.0 {
        return Err(LinkBudgetError::InvalidConfig(
            "noise_figure_db must be >= 0",
        ));
    }
    Ok(10.0 * (BOLTZMANN_J_PER_K * temp_k * bandwidth_hz * 1_000.0).log10() + noise_figure_db)
}

/// Computes the n-th Fresnel zone radius (m) at point `(d1_m, d2_m)` for frequency `freq_hz`.
pub fn compute_fresnel_radius_m(
    zone_n: u8,
    d1_m: f64,
    d2_m: f64,
    freq_hz: f64,
) -> Result<f64, LinkBudgetError> {
    if zone_n == 0 {
        return Err(LinkBudgetError::InvalidFresnelZone);
    }
    if !d1_m.is_finite() || !d2_m.is_finite() || !freq_hz.is_finite() {
        return Err(LinkBudgetError::NonFiniteInput);
    }
    if d1_m <= 0.0 || d2_m <= 0.0 {
        return Err(LinkBudgetError::InvalidDistance);
    }
    if freq_hz <= 0.0 {
        return Err(LinkBudgetError::InvalidFrequency);
    }
    let wavelength_m = SPEED_OF_LIGHT_MPS / freq_hz;
    Ok((f64::from(zone_n) * wavelength_m * d1_m * d2_m / (d1_m + d2_m)).sqrt())
}

/// Computes vertical clearance (m) between the Tx-Rx line-of-sight ray and an obstacle top.
pub fn los_clearance_m(
    tx_alt_m: f64,
    rx_alt_m: f64,
    d1_m: f64,
    d2_m: f64,
    obstacle_top_m: f64,
) -> Result<f64, LinkBudgetError> {
    let vals = [tx_alt_m, rx_alt_m, d1_m, d2_m, obstacle_top_m];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(LinkBudgetError::NonFiniteInput);
    }
    if d1_m <= 0.0 || d2_m <= 0.0 {
        return Err(LinkBudgetError::InvalidDistance);
    }
    let los_alt_m = tx_alt_m + (rx_alt_m - tx_alt_m) * (d1_m / (d1_m + d2_m));
    Ok(los_alt_m - obstacle_top_m)
}

/// Evaluates first-Fresnel clearance against a minimum clearance ratio (typically 0.60).
pub fn evaluate_fresnel_clearance(
    d1_m: f64,
    d2_m: f64,
    freq_hz: f64,
    actual_clearance_m: f64,
    min_ratio: f64,
) -> Result<FresnelAssessment, LinkBudgetError> {
    if !actual_clearance_m.is_finite() || !min_ratio.is_finite() {
        return Err(LinkBudgetError::NonFiniteInput);
    }
    if !(0.0 < min_ratio && min_ratio <= 1.0) {
        return Err(LinkBudgetError::InvalidConfig(
            "min_ratio must be in (0, 1]",
        ));
    }
    let radius_m = compute_fresnel_radius_m(1, d1_m, d2_m, freq_hz)?;
    let required_clearance_m = radius_m * min_ratio;
    let clearance_ratio = actual_clearance_m / radius_m;
    Ok(FresnelAssessment {
        zone_n: 1,
        radius_m,
        required_clearance_m,
        actual_clearance_m,
        clearance_ratio,
        passes_60_percent: actual_clearance_m >= required_clearance_m,
    })
}

/// Evaluates full RF link budget, thermal noise, fade margin, and optional Fresnel clearance.
pub fn assess_link_budget(
    distance_m: f64,
    cfg: &LinkBudgetConfig,
    obstacle: Option<ObstacleGeometry>,
) -> Result<LinkBudgetReport, LinkBudgetError> {
    cfg.validate()?;
    if !distance_m.is_finite() {
        return Err(LinkBudgetError::NonFiniteInput);
    }
    if distance_m <= 0.0 {
        return Err(LinkBudgetError::InvalidDistance);
    }
    let eirp_dbm = compute_eirp_dbm(
        cfg.tx_power_dbm,
        cfg.tx_antenna_gain_dbi,
        cfg.tx_cable_loss_db,
    )?;
    let fspl_db = compute_fspl_db(distance_m, cfg.freq_hz)?;
    let total_path_loss_db = fspl_db + cfg.extra_loss_db;
    let rx_power_dbm =
        eirp_dbm - total_path_loss_db + cfg.rx_antenna_gain_dbi - cfg.rx_cable_loss_db;
    let noise_floor_dbm =
        compute_thermal_noise_dbm(cfg.bandwidth_hz, cfg.temp_k, cfg.rx_noise_figure_db)?;
    let snr_db = rx_power_dbm - noise_floor_dbm;
    let snr_margin_db = snr_db - cfg.required_snr_db;
    let sensitivity_margin_db = cfg.rx_sensitivity_dbm.map(|sens| rx_power_dbm - sens);
    let fade_margin_db = sensitivity_margin_db.map_or(snr_margin_db, |sm| snr_margin_db.min(sm));
    let fresnel = match obstacle {
        Some(obs) => Some(evaluate_fresnel_clearance(
            obs.d1_m,
            distance_m - obs.d1_m,
            cfg.freq_hz,
            obs.clearance_m,
            cfg.min_fresnel_ratio,
        )?),
        None => None,
    };
    let fresnel_ok = fresnel.is_none_or(|f| f.passes_60_percent);
    let status = if fade_margin_db < 0.0 {
        LinkStatus::Unviable
    } else if !fresnel_ok {
        LinkStatus::Obstructed
    } else if fade_margin_db < cfg.marginal_fade_db {
        LinkStatus::Marginal
    } else {
        LinkStatus::Nominal
    };
    Ok(LinkBudgetReport {
        distance_m,
        eirp_dbm,
        fspl_db,
        total_path_loss_db,
        rx_power_dbm,
        noise_floor_dbm,
        snr_db,
        snr_margin_db,
        sensitivity_margin_db,
        fade_margin_db,
        fresnel,
        viable: fade_margin_db >= 0.0 && fresnel_ok,
        status,
    })
}

/// Estimates maximum free-space link range (m) sustaining `target_fade_margin_db`.
pub fn max_fspl_range_m(
    cfg: &LinkBudgetConfig,
    target_fade_margin_db: f64,
) -> Result<f64, LinkBudgetError> {
    cfg.validate()?;
    if !target_fade_margin_db.is_finite() {
        return Err(LinkBudgetError::NonFiniteInput);
    }
    let eirp_dbm = compute_eirp_dbm(
        cfg.tx_power_dbm,
        cfg.tx_antenna_gain_dbi,
        cfg.tx_cable_loss_db,
    )?;
    let noise_floor_dbm =
        compute_thermal_noise_dbm(cfg.bandwidth_hz, cfg.temp_k, cfg.rx_noise_figure_db)?;
    let min_rx_snr_dbm = noise_floor_dbm + cfg.required_snr_db + target_fade_margin_db;
    let min_rx_dbm = cfg.rx_sensitivity_dbm.map_or(min_rx_snr_dbm, |sens| {
        min_rx_snr_dbm.max(sens + target_fade_margin_db)
    });
    let max_fspl_db =
        eirp_dbm + cfg.rx_antenna_gain_dbi - cfg.rx_cable_loss_db - cfg.extra_loss_db - min_rx_dbm;
    let factor = 10.0_f64.powf(max_fspl_db / 20.0);
    Ok(factor * SPEED_OF_LIGHT_MPS / (4.0 * PI * cfg.freq_hz))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fspl_matches_reference_and_decade_scaling() {
        let fspl_1km = compute_fspl_db(1_000.0, 2.4e9).unwrap();
        let fspl_10km = compute_fspl_db(10_000.0, 2.4e9).unwrap();
        assert!((fspl_1km - 100.043).abs() < 0.02);
        assert!((fspl_10km - fspl_1km - 20.0).abs() < 1e-9);
    }

    #[test]
    fn thermal_noise_floor_matches_125khz_receiver() {
        let nf = compute_thermal_noise_dbm(125_000.0, DEFAULT_TEMP_K, 6.0).unwrap();
        assert!((nf - (-117.01)).abs() < 0.05);
        let eirp = compute_eirp_dbm(20.0, 3.0, 0.5).unwrap();
        assert!((eirp - 22.5).abs() < 1e-12);
    }

    #[test]
    fn validation_rejects_invalid_inputs() {
        assert_eq!(
            compute_fspl_db(0.0, 915e6),
            Err(LinkBudgetError::InvalidDistance)
        );
        assert_eq!(
            compute_fspl_db(f64::NAN, 915e6),
            Err(LinkBudgetError::NonFiniteInput)
        );
        assert_eq!(
            compute_thermal_noise_dbm(0.0, 290.0, 5.0),
            Err(LinkBudgetError::InvalidBandwidth)
        );
        assert_eq!(
            compute_thermal_noise_dbm(1e5, -1.0, 5.0),
            Err(LinkBudgetError::InvalidTemperature)
        );
        assert_eq!(
            compute_fresnel_radius_m(0, 500.0, 500.0, 915e6),
            Err(LinkBudgetError::InvalidFresnelZone)
        );
        let mut cfg = LinkBudgetConfig::default();
        cfg.min_fresnel_ratio = 1.2;
        assert!(matches!(
            cfg.validate(),
            Err(LinkBudgetError::InvalidConfig(_))
        ));
    }

    #[test]
    fn fresnel_radius_and_sixty_percent_clearance() {
        let r1 = compute_fresnel_radius_m(1, 1_000.0, 1_000.0, 915e6).unwrap();
        let r2 = compute_fresnel_radius_m(2, 1_000.0, 1_000.0, 915e6).unwrap();
        assert!((r1 - 12.799).abs() < 0.05);
        assert!((r2 / r1 - 2.0_f64.sqrt()).abs() < 1e-9);
        let pass = evaluate_fresnel_clearance(1_000.0, 1_000.0, 915e6, r1 * 0.60, 0.60).unwrap();
        let fail = evaluate_fresnel_clearance(1_000.0, 1_000.0, 915e6, r1 * 0.59, 0.60).unwrap();
        assert!(pass.passes_60_percent);
        assert!(!fail.passes_60_percent);
        let clear = los_clearance_m(100.0, 140.0, 1_000.0, 1_000.0, 110.0).unwrap();
        assert!((clear - 10.0).abs() < 1e-12);
    }

    #[test]
    fn link_assessment_statuses_and_max_range_roundtrip() {
        let cfg = LinkBudgetConfig::default();
        let ok = assess_link_budget(
            2_000.0,
            &cfg,
            Some(ObstacleGeometry {
                d1_m: 1_000.0,
                clearance_m: 10.0,
            }),
        )
        .unwrap();
        assert!(ok.viable);
        assert_eq!(ok.status, LinkStatus::Nominal);
        let obs = assess_link_budget(
            2_000.0,
            &cfg,
            Some(ObstacleGeometry {
                d1_m: 1_000.0,
                clearance_m: 5.0,
            }),
        )
        .unwrap();
        assert!(!obs.viable);
        assert_eq!(obs.status, LinkStatus::Obstructed);
        let max_d = max_fspl_range_m(&cfg, 10.0).unwrap();
        let at_max = assess_link_budget(max_d, &cfg, None).unwrap();
        assert!((at_max.fade_margin_db - 10.0).abs() < 1e-6);
        let too_far = assess_link_budget(max_d * 4.0, &cfg, None).unwrap();
        assert_eq!(too_far.status, LinkStatus::Unviable);
        assert!(!too_far.viable);
    }
}
