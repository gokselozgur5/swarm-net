//! RF-silent optical strobe ID decoder and bearing triangulation localizer.

use crate::vec3::Vec3;

/// Optical spectrum band used by the beacon emitter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpticalBand {
    Infrared850nm,
    Infrared940nm,
    VisibleRed,
    VisibleGreen,
}

/// Errors returned by optical strobe decoding and bearing triangulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpticalBeaconError {
    InvalidConfig,
    InvalidStrobeSequence,
    PreambleMismatch,
    ChecksumMismatch,
    InsufficientBearings,
    InvalidBearing,
    SingularGeometry,
}

/// Configuration for optical strobe pulse decoding and encoding.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StrobeConfig {
    pub slot_duration_ms: f64,
    pub tolerance_ratio: f64,
    pub min_contrast: f64,
    pub preamble: u8,
}

impl Default for StrobeConfig {
    fn default() -> Self {
        Self { slot_duration_ms: 10.0, tolerance_ratio: 0.25, min_contrast: 0.35, preamble: 0xA }
    }
}

impl StrobeConfig {
    /// Validates timing, tolerance, contrast, and 4-bit preamble bounds.
    pub fn validate(&self) -> Result<(), OpticalBeaconError> {
        let valid_slot = self.slot_duration_ms.is_finite() && self.slot_duration_ms > 0.0;
        let valid_tol = self.tolerance_ratio.is_finite() && (0.0..=0.45).contains(&self.tolerance_ratio);
        let valid_con = self.min_contrast.is_finite() && (0.0..=1.0).contains(&self.min_contrast);
        if !valid_slot || !valid_tol || !valid_con || self.preamble > 0x0F {
            return Err(OpticalBeaconError::InvalidConfig);
        }
        Ok(())
    }
}

/// Single observed optical pulse segment (lit or dark interval).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StrobePulse {
    pub duration_ms: f64,
    pub is_lit: bool,
    pub intensity: f64,
}

/// Decoded optical beacon identity and link quality payload.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeaconPayload {
    pub beacon_id: u16,
    pub flags: u8,
    pub band: OpticalBand,
    pub signal_strength: f64,
}

/// Computes a 4-bit CRC over the 16-bit beacon ID and 4-bit flags.
pub fn compute_strobe_crc4(beacon_id: u16, flags: u8) -> u8 {
    let payload = ((beacon_id as u32) << 4) | ((flags & 0x0F) as u32);
    let mut crc = 0x0F_u8;
    for shift in (0..20).rev() {
        let bit = ((payload >> shift) & 1) as u8;
        let msb = (crc >> 3) & 1;
        crc = ((crc << 1) & 0x0F) ^ if msb ^ bit != 0 { 0x03 } else { 0 };
    }
    crc & 0x0F
}

/// Encodes beacon ID and 4-bit flags into RLE optical strobe pulses.
pub fn encode_strobe_pulses(
    beacon_id: u16, flags: u8, cfg: &StrobeConfig,
) -> Result<Vec<StrobePulse>, OpticalBeaconError> {
    cfg.validate()?;
    if flags > 0x0F { return Err(OpticalBeaconError::InvalidConfig); }
    let crc = compute_strobe_crc4(beacon_id, flags) as u32;
    let frame = ((cfg.preamble as u32) << 24) | ((beacon_id as u32) << 8) | ((flags as u32) << 4) | crc;
    let mut pulses: Vec<StrobePulse> = Vec::new();
    for shift in (0..28).rev() {
        let bit = ((frame >> shift) & 1) == 1;
        if let Some(last) = pulses.last_mut().filter(|p| p.is_lit == bit) {
            last.duration_ms += cfg.slot_duration_ms;
        } else {
            let intensity = if bit { 1.0 } else { 0.0 };
            pulses.push(StrobePulse { duration_ms: cfg.slot_duration_ms, is_lit: bit, intensity });
        }
    }
    Ok(pulses)
}

/// Decodes an RLE sequence of optical strobe pulses into a validated beacon payload.
pub fn decode_strobe_pulses(
    pulses: &[StrobePulse],
    band: OpticalBand,
    cfg: &StrobeConfig,
) -> Result<BeaconPayload, OpticalBeaconError> {
    cfg.validate()?;
    if pulses.is_empty() { return Err(OpticalBeaconError::InvalidStrobeSequence); }
    let (mut bits, mut lit_sum, mut lit_count) = (Vec::with_capacity(28), 0.0, 0_usize);
    for p in pulses {
        if !p.duration_ms.is_finite() || p.duration_ms <= 0.0 || !p.intensity.is_finite() {
            return Err(OpticalBeaconError::InvalidStrobeSequence);
        }
        if p.is_lit {
            if p.intensity < cfg.min_contrast { return Err(OpticalBeaconError::InvalidStrobeSequence); }
            lit_sum += p.intensity;
            lit_count += 1;
        }
        let ratio = p.duration_ms / cfg.slot_duration_ms;
        let slots = ratio.round();
        if slots < 1.0 || (ratio - slots).abs() > cfg.tolerance_ratio || bits.len() + (slots as usize) > 28 {
            return Err(OpticalBeaconError::InvalidStrobeSequence);
        }
        bits.extend(std::iter::repeat(p.is_lit).take(slots as usize));
    }
    if bits.len() != 28 || lit_count == 0 { return Err(OpticalBeaconError::InvalidStrobeSequence); }
    let frame = bits.iter().fold(0_u32, |acc, &b| (acc << 1) | u32::from(b));
    if ((frame >> 24) & 0x0F) as u8 != cfg.preamble { return Err(OpticalBeaconError::PreambleMismatch); }
    let (beacon_id, flags, rx_crc) = (((frame >> 8) & 0xFFFF) as u16, ((frame >> 4) & 0x0F) as u8, (frame & 0x0F) as u8);
    if compute_strobe_crc4(beacon_id, flags) != rx_crc { return Err(OpticalBeaconError::ChecksumMismatch); }
    Ok(BeaconPayload { beacon_id, flags, band, signal_strength: (lit_sum / lit_count as f64).clamp(0.0, 1.0) })
}

/// Line-of-sight bearing observation from an optical receiver node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BearingObservation {
    pub observer_id: u32,
    pub observer_pos: Vec3,
    pub azimuth_rad: f64,
    pub elevation_rad: f64,
    pub snr_db: f64,
    pub band: OpticalBand,
}

/// Configuration for multi-observer optical bearing triangulation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TriangulationConfig {
    pub min_angular_sep_rad: f64,
    pub max_rms_angle_rad: f64,
    pub min_snr_db: f64,
    pub regularization: f64,
}

impl Default for TriangulationConfig {
    fn default() -> Self {
        Self { min_angular_sep_rad: 0.05, max_rms_angle_rad: 0.15, min_snr_db: 3.0, regularization: 1e-6 }
    }
}

impl TriangulationConfig {
    /// Validates minimum ray separation, error threshold, and regularization.
    pub fn validate(&self) -> Result<(), OpticalBeaconError> {
        let half_pi = std::f64::consts::FRAC_PI_2;
        let sep_ok = self.min_angular_sep_rad.is_finite() && (0.0..=half_pi).contains(&self.min_angular_sep_rad);
        let rms_ok = self.max_rms_angle_rad.is_finite() && self.max_rms_angle_rad > 0.0;
        let reg_ok = self.min_snr_db.is_finite() && self.regularization.is_finite() && self.regularization >= 0.0;
        if !sep_ok || !rms_ok || !reg_ok { return Err(OpticalBeaconError::InvalidConfig); }
        Ok(())
    }
}

/// Triangulated 3D optical beacon position and geometric quality metrics.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TriangulatedBeacon {
    pub position: Vec3,
    pub rms_angular_error_rad: f64,
    pub gdop: f64,
    pub confidence: f64,
    pub used_observers: usize,
}
