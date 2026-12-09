use std::fmt;

/// Speed of light in vacuum (m/s).
pub const SPEED_OF_LIGHT_MPS: f64 = 299_792_458.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkBudgetConfig {
    pub tx_power_dbm: f64,
    pub tx_gain_dbi: f64,
    pub rx_gain_dbi: f64,
    pub cable_loss_db: f64,
    pub rx_sensitivity_dbm: f64,
    pub freq_hz: f64,
    pub distance_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkBudgetResult {
    pub fspl_db: f64,
    pub rx_power_dbm: f64,
    pub fade_margin_db: f64,
    pub max_range_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkBudgetError {
    NonFiniteInput,
    NonPositiveFrequency,
    NonPositiveDistance,
    NegativeCableLoss,
}

impl fmt::Display for LinkBudgetError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteInput => write!(f, "all link budget inputs must be finite"),
            Self::NonPositiveFrequency => write!(f, "frequency must be positive"),
            Self::NonPositiveDistance => write!(f, "distance must be positive"),
            Self::NegativeCableLoss => write!(f, "cable loss must be non-negative"),
        }
    }
}

impl std::error::Error for LinkBudgetError {}

pub fn validate_link_config(cfg: &LinkBudgetConfig) -> Result<(), LinkBudgetError> {
    let vals = [
        cfg.tx_power_dbm,
        cfg.tx_gain_dbi,
        cfg.rx_gain_dbi,
        cfg.cable_loss_db,
        cfg.rx_sensitivity_dbm,
        cfg.freq_hz,
        cfg.distance_m,
    ];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(LinkBudgetError::NonFiniteInput);
    }
    if cfg.freq_hz <= 0.0 {
        return Err(LinkBudgetError::NonPositiveFrequency);
    }
    if cfg.distance_m <= 0.0 {
        return Err(LinkBudgetError::NonPositiveDistance);
    }
    if cfg.cable_loss_db < 0.0 {
        return Err(LinkBudgetError::NegativeCableLoss);
    }
    Ok(())
}

pub fn compute_fspl_db(distance_m: f64, freq_hz: f64) -> Result<f64, LinkBudgetError> {
    if !distance_m.is_finite() || !freq_hz.is_finite() {
        return Err(LinkBudgetError::NonFiniteInput);
    }
    if freq_hz <= 0.0 {
        return Err(LinkBudgetError::NonPositiveFrequency);
    }
    if distance_m <= 0.0 {
        return Err(LinkBudgetError::NonPositiveDistance);
    }
    let ratio = 4.0 * std::f64::consts::PI * distance_m * freq_hz / SPEED_OF_LIGHT_MPS;
    Ok(20.0 * ratio.log10())
}

pub fn compute_link_budget(cfg: &LinkBudgetConfig) -> Result<LinkBudgetResult, LinkBudgetError> {
    validate_link_config(cfg)?;
    let fspl_db = compute_fspl_db(cfg.distance_m, cfg.freq_hz)?;
    let eirp_plus_rx = cfg.tx_power_dbm + cfg.tx_gain_dbi + cfg.rx_gain_dbi - cfg.cable_loss_db;
    let rx_power_dbm = eirp_plus_rx - fspl_db;
    let fade_margin_db = rx_power_dbm - cfg.rx_sensitivity_dbm;
    let max_fspl_db = eirp_plus_rx - cfg.rx_sensitivity_dbm;
    let max_range_m =
        (SPEED_OF_LIGHT_MPS / (4.0 * std::f64::consts::PI * cfg.freq_hz)) * 10f64.powf(max_fspl_db / 20.0);
    Ok(LinkBudgetResult {
        fspl_db,
        rx_power_dbm,
        fade_margin_db,
        max_range_m,
    })
}
