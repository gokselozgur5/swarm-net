//! GPS 10-bit 1024-week rollover resolver and GPS-to-UTC epoch converter.

/// Seconds in one GPS week (7 * 86400).
pub const SECONDS_PER_WEEK: i64 = 604_800;

/// Unix timestamp of the GPS epoch (1980-01-06T00:00:00Z).
pub const GPS_EPOCH_UNIX_SEC: i64 = 315_964_800;

/// Number of weeks in a 10-bit GPS week rollover cycle.
pub const GPS_WEEK_MODULO: i32 = 1024;

/// Validation and conversion errors for GNSS week rollover.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GnssRolloverError {
    NegativeWeek,
    TowOutOfRange,
    NegativeReferenceWeek,
}

/// Configuration for GPS 10-bit week rollover resolution and UTC conversion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GnssRolloverConfig {
    pub reference_week: i32,
    pub leap_seconds: i32,
}

impl Default for GnssRolloverConfig {
    fn default() -> Self {
        Self {
            reference_week: 2295,
            leap_seconds: 18,
        }
    }
}

/// Validate GPS week, time-of-week (TOW), and rollover configuration.
pub fn validate_gnss_inputs(
    week: i32,
    tow_sec: f64,
    config: &GnssRolloverConfig,
) -> Result<(), GnssRolloverError> {
    if config.reference_week < 0 {
        return Err(GnssRolloverError::NegativeReferenceWeek);
    }
    if week < 0 {
        return Err(GnssRolloverError::NegativeWeek);
    }
    if !tow_sec.is_finite() || tow_sec < 0.0 || tow_sec >= SECONDS_PER_WEEK as f64 {
        return Err(GnssRolloverError::TowOutOfRange);
    }
    Ok(())
}

/// Resolve a 10-bit truncated GPS week against a reference week.
pub fn resolve_gps_week(week: i32, reference_week: i32) -> Result<i32, GnssRolloverError> {
    if reference_week < 0 {
        return Err(GnssRolloverError::NegativeReferenceWeek);
    }
    if week < 0 {
        return Err(GnssRolloverError::NegativeWeek);
    }
    let epoch_base = (reference_week / GPS_WEEK_MODULO) * GPS_WEEK_MODULO;
    let mut resolved = epoch_base + (week % GPS_WEEK_MODULO);
    if resolved < reference_week {
        resolved += GPS_WEEK_MODULO;
    }
    Ok(resolved)
}

/// Convert GPS week and time-of-week (TOW) to UTC Unix seconds.
pub fn gps_to_utc_unix_sec(
    week: i32,
    tow_sec: f64,
    config: &GnssRolloverConfig,
) -> Result<f64, GnssRolloverError> {
    validate_gnss_inputs(week, tow_sec, config)?;
    let full_week = resolve_gps_week(week, config.reference_week)? as i64;
    let gps_week_unix = GPS_EPOCH_UNIX_SEC + full_week * SECONDS_PER_WEEK;
    Ok(gps_week_unix as f64 + tow_sec - config.leap_seconds as f64)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resolves_rollover_after_reference_week() {
        assert_eq!(resolve_gps_week(250, 2295).unwrap(), 2298);
        assert_eq!(resolve_gps_week(0, 2048).unwrap(), 2048);
        assert_eq!(resolve_gps_week(10, 2060).unwrap(), 3082);
    }

    #[test]
    fn converts_gps_to_utc_unix_seconds() {
        let cfg = GnssRolloverConfig {
            reference_week: 2048,
            leap_seconds: 18,
        };
        let utc = gps_to_utc_unix_sec(0, 100.5, &cfg).unwrap();
        let expected = (GPS_EPOCH_UNIX_SEC + 2048 * SECONDS_PER_WEEK) as f64 + 100.5 - 18.0;
        assert!((utc - expected).abs() < 1e-9);
    }

    #[test]
    fn rejects_invalid_inputs() {
        let cfg = GnssRolloverConfig::default();
        assert_eq!(
            validate_gnss_inputs(-1, 0.0, &cfg),
            Err(GnssRolloverError::NegativeWeek)
        );
        assert_eq!(
            validate_gnss_inputs(10, -0.1, &cfg),
            Err(GnssRolloverError::TowOutOfRange)
        );
        assert_eq!(
            validate_gnss_inputs(10, SECONDS_PER_WEEK as f64, &cfg),
            Err(GnssRolloverError::TowOutOfRange)
        );
        let bad_cfg = GnssRolloverConfig {
            reference_week: -5,
            leap_seconds: 18,
        };
        assert_eq!(
            validate_gnss_inputs(10, 0.0, &bad_cfg),
            Err(GnssRolloverError::NegativeReferenceWeek)
        );
    }
}
