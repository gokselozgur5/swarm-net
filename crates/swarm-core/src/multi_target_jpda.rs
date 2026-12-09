//! Mahalanobis-gated multi-target track association and lifecycle manager.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrackState {
    Tentative,
    Confirmed,
    Coasted,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JpdaError {
    InvalidInput,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JpdaConfig {
    pub gate_threshold: f64,
    pub confirm_hits: usize,
    pub max_coast_misses: usize,
    pub process_noise: f64,
}

impl Default for JpdaConfig {
    fn default() -> Self {
        Self {
            gate_threshold: 9.21,
            confirm_hits: 3,
            max_coast_misses: 5,
            process_noise: 0.5,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Track {
    pub id: u64,
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub cov_diag: [f64; 3],
    pub state: TrackState,
    pub hits: usize,
    pub misses: usize,
}

pub fn validate_vec3(v: [f64; 3]) -> Result<(), JpdaError> {
    if v.iter().all(|x| x.is_finite()) {
        Ok(())
    } else {
        Err(JpdaError::InvalidInput)
    }
}
