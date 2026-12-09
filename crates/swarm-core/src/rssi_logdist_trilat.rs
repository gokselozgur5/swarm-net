#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RssiLogDistConfig {
    pub tx_power_1m_dbm: f64,
    pub path_loss_exp: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RssiAnchor2D {
    pub x_m: f64,
    pub y_m: f64,
    pub rssi_dbm: f64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RssiTrilatError {
    InsufficientAnchors,
    NonFiniteInput,
    InvalidPathLossExponent,
    SingularGeometry,
}

pub fn validate_config(cfg: &RssiLogDistConfig) -> Result<(), RssiTrilatError> {
    if !cfg.tx_power_1m_dbm.is_finite() || !cfg.path_loss_exp.is_finite() {
        return Err(RssiTrilatError::NonFiniteInput);
    }
    if cfg.path_loss_exp <= 0.0 {
        return Err(RssiTrilatError::InvalidPathLossExponent);
    }
    Ok(())
}

pub fn validate_anchors(anchors: &[RssiAnchor2D]) -> Result<(), RssiTrilatError> {
    if anchors.len() < 3 {
        return Err(RssiTrilatError::InsufficientAnchors);
    }
    for a in anchors {
        if !a.x_m.is_finite() || !a.y_m.is_finite() || !a.rssi_dbm.is_finite() {
            return Err(RssiTrilatError::NonFiniteInput);
        }
    }
    Ok(())
}
