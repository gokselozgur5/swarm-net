//! CRSF/ELRS 10-byte link-statistics parser and RF link quality scorer.

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CrsfLinkError {
    InvalidLength(usize),
    InvalidLinkQuality { field: &'static str, value: u8 },
    InvalidAntenna(u8),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrsfLinkStats {
    pub uplink_rssi_1_dbm: i16,
    pub uplink_rssi_2_dbm: i16,
    pub uplink_lq: u8,
    pub uplink_snr_db: i8,
    pub active_antenna: u8,
    pub rf_mode: u8,
    pub tx_power: u8,
    pub downlink_rssi_dbm: i16,
    pub downlink_lq: u8,
    pub downlink_snr_db: i8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrsfLinkConfig {
    pub failsafe_rssi_dbm: i16,
    pub failsafe_lq: u8,
    pub failsafe_snr_db: i8,
}

impl Default for CrsfLinkConfig {
    fn default() -> Self {
        Self {
            failsafe_rssi_dbm: -105,
            failsafe_lq: 50,
            failsafe_snr_db: -10,
        }
    }
}

impl CrsfLinkStats {
    pub fn unpack(payload: &[u8]) -> Result<Self, CrsfLinkError> {
        if payload.len() != 10 {
            return Err(CrsfLinkError::InvalidLength(payload.len()));
        }
        if payload[2] > 100 {
            return Err(CrsfLinkError::InvalidLinkQuality {
                field: "uplink_lq",
                value: payload[2],
            });
        }
        if payload[4] > 1 {
            return Err(CrsfLinkError::InvalidAntenna(payload[4]));
        }
        if payload[8] > 100 {
            return Err(CrsfLinkError::InvalidLinkQuality {
                field: "downlink_lq",
                value: payload[8],
            });
        }
        Ok(Self {
            uplink_rssi_1_dbm: -(payload[0] as i16),
            uplink_rssi_2_dbm: -(payload[1] as i16),
            uplink_lq: payload[2],
            uplink_snr_db: payload[3] as i8,
            active_antenna: payload[4],
            rf_mode: payload[5],
            tx_power: payload[6],
            downlink_rssi_dbm: -(payload[7] as i16),
            downlink_lq: payload[8],
            downlink_snr_db: payload[9] as i8,
        })
    }

    pub fn pack(&self) -> Result<[u8; 10], CrsfLinkError> {
        if self.uplink_lq > 100 {
            return Err(CrsfLinkError::InvalidLinkQuality {
                field: "uplink_lq",
                value: self.uplink_lq,
            });
        }
        if self.active_antenna > 1 {
            return Err(CrsfLinkError::InvalidAntenna(self.active_antenna));
        }
        if self.downlink_lq > 100 {
            return Err(CrsfLinkError::InvalidLinkQuality {
                field: "downlink_lq",
                value: self.downlink_lq,
            });
        }
        Ok([
            (-self.uplink_rssi_1_dbm).clamp(0, 255) as u8,
            (-self.uplink_rssi_2_dbm).clamp(0, 255) as u8,
            self.uplink_lq,
            self.uplink_snr_db as u8,
            self.active_antenna,
            self.rf_mode,
            self.tx_power,
            (-self.downlink_rssi_dbm).clamp(0, 255) as u8,
            self.downlink_lq,
            self.downlink_snr_db as u8,
        ])
    }
}

impl CrsfLinkStats {
    pub fn best_uplink_rssi_dbm(&self) -> i16 {
        self.uplink_rssi_1_dbm.max(self.uplink_rssi_2_dbm)
    }

    pub fn failsafe_margin_db(&self, cfg: &CrsfLinkConfig) -> i16 {
        self.best_uplink_rssi_dbm() - cfg.failsafe_rssi_dbm
    }

    pub fn is_failsafe_risk(&self, cfg: &CrsfLinkConfig) -> bool {
        self.best_uplink_rssi_dbm() <= cfg.failsafe_rssi_dbm
            || self.uplink_lq < cfg.failsafe_lq
            || self.uplink_snr_db < cfg.failsafe_snr_db
    }

    pub fn link_quality_score(&self, cfg: &CrsfLinkConfig) -> f64 {
        let lq_norm = f64::from(self.uplink_lq) / 100.0;
        let rssi_span = f64::from(-50 - cfg.failsafe_rssi_dbm).max(1.0);
        let rssi_norm = (f64::from(self.best_uplink_rssi_dbm() - cfg.failsafe_rssi_dbm)
            / rssi_span)
            .clamp(0.0, 1.0);
        let snr_span = f64::from(10 - cfg.failsafe_snr_db).max(1.0);
        let snr_norm =
            (f64::from(self.uplink_snr_db - cfg.failsafe_snr_db) / snr_span).clamp(0.0, 1.0);
        0.5 * lq_norm + 0.3 * rssi_norm + 0.2 * snr_norm
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_and_scoring() {
        let raw = [75, 82, 98, 6, 0, 2, 3, 80, 95, 5];
        let stats = CrsfLinkStats::unpack(&raw).unwrap();
        assert_eq!(stats.best_uplink_rssi_dbm(), -75);
        assert_eq!(stats.pack().unwrap(), raw);
        let cfg = CrsfLinkConfig::default();
        assert!(!stats.is_failsafe_risk(&cfg));
        assert_eq!(stats.failsafe_margin_db(&cfg), 30);
        assert!(stats.link_quality_score(&cfg) > 0.8);
    }

    #[test]
    fn guards_and_failsafe_risk() {
        assert_eq!(
            CrsfLinkStats::unpack(&[0; 9]),
            Err(CrsfLinkError::InvalidLength(9))
        );
        let bad_lq = [70, 70, 101, 0, 0, 0, 0, 70, 100, 0];
        assert!(matches!(
            CrsfLinkStats::unpack(&bad_lq),
            Err(CrsfLinkError::InvalidLinkQuality { .. })
        ));
        let bad_ant = [70, 70, 100, 0, 2, 0, 0, 70, 100, 0];
        assert_eq!(
            CrsfLinkStats::unpack(&bad_ant),
            Err(CrsfLinkError::InvalidAntenna(2))
        );
        let weak = CrsfLinkStats::unpack(&[110, 108, 40, 244, 1, 1, 1, 105, 50, 246]).unwrap();
        let cfg = CrsfLinkConfig::default();
        assert!(weak.is_failsafe_risk(&cfg));
        assert_eq!(weak.failsafe_margin_db(&cfg), -3);
    }
}
