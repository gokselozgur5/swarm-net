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

pub fn rssi_to_range_m(rssi_dbm: f64, cfg: &RssiLogDistConfig) -> Result<f64, RssiTrilatError> {
    validate_config(cfg)?;
    if !rssi_dbm.is_finite() {
        return Err(RssiTrilatError::NonFiniteInput);
    }
    let exp = (cfg.tx_power_1m_dbm - rssi_dbm) / (10.0 * cfg.path_loss_exp);
    Ok(10.0_f64.powf(exp))
}

pub fn trilaterate_2d_rssi(
    anchors: &[RssiAnchor2D],
    cfg: &RssiLogDistConfig,
) -> Result<(f64, f64), RssiTrilatError> {
    validate_config(cfg)?;
    validate_anchors(anchors)?;
    let d0 = rssi_to_range_m(anchors[0].rssi_dbm, cfg)?;
    let (x0, y0) = (anchors[0].x_m, anchors[0].y_m);
    let (mut ata00, mut ata01, mut ata11) = (0.0, 0.0, 0.0);
    let (mut atb0, mut atb1) = (0.0, 0.0);
    for a in &anchors[1..] {
        let di = rssi_to_range_m(a.rssi_dbm, cfg)?;
        let ax = a.x_m - x0;
        let ay = a.y_m - y0;
        let b = 0.5 * (a.x_m * a.x_m - x0 * x0 + a.y_m * a.y_m - y0 * y0 - di * di + d0 * d0);
        ata00 += ax * ax;
        ata01 += ax * ay;
        ata11 += ay * ay;
        atb0 += ax * b;
        atb1 += ay * b;
    }
    let det = ata00 * ata11 - ata01 * ata01;
    if det.abs() < 1e-12 {
        return Err(RssiTrilatError::SingularGeometry);
    }
    Ok((
        (ata11 * atb0 - ata01 * atb1) / det,
        (ata00 * atb1 - ata01 * atb0) / det,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> RssiLogDistConfig {
        RssiLogDistConfig {
            tx_power_1m_dbm: -40.0,
            path_loss_exp: 2.0,
        }
    }

    #[test]
    fn range_at_1m_and_10m() {
        assert!((rssi_to_range_m(-40.0, &cfg()).unwrap() - 1.0).abs() < 1e-9);
        assert!((rssi_to_range_m(-60.0, &cfg()).unwrap() - 10.0).abs() < 1e-9);
    }

    #[test]
    fn trilaterate_recovers_exact_position() {
        let c = cfg();
        let r = |d: f64| c.tx_power_1m_dbm - 10.0 * c.path_loss_exp * d.log10();
        let anchors = [
            RssiAnchor2D {
                x_m: 0.0,
                y_m: 0.0,
                rssi_dbm: r(5.0),
            },
            RssiAnchor2D {
                x_m: 6.0,
                y_m: 0.0,
                rssi_dbm: r(5.0),
            },
            RssiAnchor2D {
                x_m: 0.0,
                y_m: 8.0,
                rssi_dbm: r(5.0),
            },
        ];
        let (x, y) = trilaterate_2d_rssi(&anchors, &c).unwrap();
        assert!((x - 3.0).abs() < 1e-6 && (y - 4.0).abs() < 1e-6);
    }

    #[test]
    fn guards_reject_invalid_inputs() {
        let bad_cfg = RssiLogDistConfig {
            tx_power_1m_dbm: -40.0,
            path_loss_exp: 0.0,
        };
        assert_eq!(
            validate_config(&bad_cfg),
            Err(RssiTrilatError::InvalidPathLossExponent)
        );
        let few = [RssiAnchor2D {
            x_m: 0.0,
            y_m: 0.0,
            rssi_dbm: -40.0,
        }; 2];
        assert_eq!(
            trilaterate_2d_rssi(&few, &cfg()),
            Err(RssiTrilatError::InsufficientAnchors)
        );
        let nan_a = [RssiAnchor2D {
            x_m: f64::NAN,
            y_m: 0.0,
            rssi_dbm: -40.0,
        }; 3];
        assert_eq!(
            trilaterate_2d_rssi(&nan_a, &cfg()),
            Err(RssiTrilatError::NonFiniteInput)
        );
        let col = [
            RssiAnchor2D {
                x_m: 0.0,
                y_m: 0.0,
                rssi_dbm: -40.0,
            },
            RssiAnchor2D {
                x_m: 1.0,
                y_m: 0.0,
                rssi_dbm: -40.0,
            },
            RssiAnchor2D {
                x_m: 2.0,
                y_m: 0.0,
                rssi_dbm: -40.0,
            },
        ];
        assert_eq!(
            trilaterate_2d_rssi(&col, &cfg()),
            Err(RssiTrilatError::SingularGeometry)
        );
    }
}
