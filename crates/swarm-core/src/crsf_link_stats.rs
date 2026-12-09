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
