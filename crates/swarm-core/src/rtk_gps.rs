//! RTK GPS fix quality and RTCM3 baseline validation primitives.

/// RTK positioning fix mode ordered by precision.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum RtkFixMode {
    NoFix,
    Single,
    Dgps,
    RtkFloat,
    RtkFixed,
}

/// Errors produced by RTK GPS validation.
#[derive(Debug, Clone, PartialEq)]
pub enum RtkError {
    StaleCorrections { age_ms: u64, max_age_ms: u64 },
    InsufficientSatellites { count: u8, min_required: u8 },
    ExcessiveHdop { hdop: f64, max_hdop: f64 },
    BaselineTooLong { baseline_m: f64, max_m: f64 },
}

/// Configuration thresholds for RTK precision readiness.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RtkConfig {
    pub max_rtcm_age_ms: u64,
    pub min_satellites: u8,
    pub max_hdop: f64,
    pub max_baseline_m: f64,
}

impl Default for RtkConfig {
    fn default() -> Self {
        Self {
            max_rtcm_age_ms: 2_000,
            min_satellites: 8,
            max_hdop: 1.5,
            max_baseline_m: 20_000.0,
        }
    }
}

/// Snapshot of an RTK GPS solution.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RtkSolution {
    pub mode: RtkFixMode,
    pub satellites: u8,
    pub hdop: f64,
    pub rtcm_age_ms: u64,
    pub baseline_m: f64,
}
