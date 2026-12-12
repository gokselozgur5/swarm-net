//! 5.8 GHz FPV VTX channel deconfliction with IMD3 avoidance.

/// Configuration for 5.8 GHz VTX channel deconfliction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VtxDeconflictConfig {
    /// Minimum center-frequency spacing between any two channels (MHz).
    pub min_spacing_mhz: f64,
    /// Minimum guard from any third-order intermodulation (IMD3) product (MHz).
    pub imd3_guard_mhz: f64,
}

impl Default for VtxDeconflictConfig {
    fn default() -> Self {
        Self {
            min_spacing_mhz: 35.0,
            imd3_guard_mhz: 20.0,
        }
    }
}

/// Errors returned by VTX channel deconfliction.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VtxDeconflictError {
    /// Candidate channel band is empty.
    EmptyBand,
    /// Minimum spacing or IMD3 guard is not positive and finite.
    InvalidSpacing,
    /// Candidate frequencies contain non-finite or non-positive values.
    InvalidFrequency,
    /// Fewer conflict-free channels exist than requested UAVs.
    InsufficientChannels { requested: usize, available: usize },
}

/// Validate deconfliction configuration and candidate channel frequencies.
pub fn validate_inputs(
    candidates_mhz: &[f64],
    config: VtxDeconflictConfig,
) -> Result<(), VtxDeconflictError> {
    if candidates_mhz.is_empty() {
        return Err(VtxDeconflictError::EmptyBand);
    }
    if !config.min_spacing_mhz.is_finite()
        || config.min_spacing_mhz <= 0.0
        || !config.imd3_guard_mhz.is_finite()
        || config.imd3_guard_mhz <= 0.0
    {
        return Err(VtxDeconflictError::InvalidSpacing);
    }
    if candidates_mhz.iter().any(|&f| !f.is_finite() || f <= 0.0) {
        return Err(VtxDeconflictError::InvalidFrequency);
    }
    Ok(())
}

/// Return true if `candidate_mhz` satisfies spacing and IMD3 guards against `assigned`.
pub fn is_channel_conflict_free(
    candidate_mhz: f64,
    assigned: &[f64],
    config: VtxDeconflictConfig,
) -> bool {
    if !candidate_mhz.is_finite() || assigned.iter().any(|f| !f.is_finite()) {
        return false;
    }
    if assigned
        .iter()
        .any(|&f| (candidate_mhz - f).abs() < config.min_spacing_mhz)
    {
        return false;
    }
    for (i, &f1) in assigned.iter().enumerate() {
        for &f2 in &assigned[i + 1..] {
            let imd_a = 2.0 * f1 - f2;
            let imd_b = 2.0 * f2 - f1;
            if (candidate_mhz - imd_a).abs() < config.imd3_guard_mhz
                || (candidate_mhz - imd_b).abs() < config.imd3_guard_mhz
            {
                return false;
            }
        }
    }
    true
}

/// Greedily allocate `uav_count` conflict-free 5.8 GHz VTX channels.
pub fn allocate_vtx_channels(
    candidates_mhz: &[f64],
    uav_count: usize,
    config: VtxDeconflictConfig,
) -> Result<Vec<f64>, VtxDeconflictError> {
    validate_inputs(candidates_mhz, config)?;
    let mut sorted = candidates_mhz.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let mut assigned = Vec::with_capacity(uav_count);
    for &freq in &sorted {
        if assigned.len() == uav_count {
            break;
        }
        if is_channel_conflict_free(freq, &assigned, config) {
            assigned.push(freq);
        }
    }
    if assigned.len() < uav_count {
        return Err(VtxDeconflictError::InsufficientChannels {
            requested: uav_count,
            available: assigned.len(),
        });
    }
    Ok(assigned)
}

#[cfg(test)]
mod tests {
    use super::*;

    const RACEBAND: [f64; 8] = [
        5658.0, 5695.0, 5732.0, 5769.0, 5806.0, 5843.0, 5880.0, 5917.0,
    ];

    #[test]
    fn rejects_empty_band_and_invalid_spacing() {
        let cfg = VtxDeconflictConfig::default();
        assert_eq!(
            allocate_vtx_channels(&[], 1, cfg),
            Err(VtxDeconflictError::EmptyBand)
        );
        let bad = VtxDeconflictConfig {
            min_spacing_mhz: 0.0,
            imd3_guard_mhz: 20.0,
        };
        assert_eq!(
            allocate_vtx_channels(&RACEBAND, 1, bad),
            Err(VtxDeconflictError::InvalidSpacing)
        );
    }

    #[test]
    fn avoids_imd3_and_enforces_spacing() {
        let cfg = VtxDeconflictConfig::default();
        let ch = allocate_vtx_channels(&RACEBAND, 4, cfg).expect("4 channels");
        assert_eq!(ch.len(), 4);
        assert!(is_channel_conflict_free(ch[3], &ch[..3], cfg));
        assert!(!is_channel_conflict_free(5732.0, &[5658.0, 5695.0], cfg));
    }

    #[test]
    fn rejects_non_finite_channel_as_free() {
        let cfg = VtxDeconflictConfig {
            min_spacing_mhz: 35.0,
            imd3_guard_mhz: 20.0,
        };
        assert!(!is_channel_conflict_free(5740.0, &[5760.0], cfg));
        assert!(is_channel_conflict_free(5800.0, &[5760.0], cfg));
        assert!(!is_channel_conflict_free(f64::NAN, &[5760.0], cfg));
        assert!(!is_channel_conflict_free(f64::INFINITY, &[5760.0], cfg));
        assert!(!is_channel_conflict_free(5740.0, &[f64::NAN], cfg));
    }

    #[test]
    fn reports_insufficient_channels() {
        let cfg = VtxDeconflictConfig::default();
        let err = allocate_vtx_channels(&RACEBAND, 8, cfg).unwrap_err();
        assert!(matches!(
            err,
            VtxDeconflictError::InsufficientChannels { .. }
        ));
    }
}
