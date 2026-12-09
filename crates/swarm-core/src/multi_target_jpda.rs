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

pub struct JpdaTracker {
    pub config: JpdaConfig,
    pub tracks: Vec<Track>,
    next_id: u64,
}

impl JpdaTracker {
    pub fn new(config: JpdaConfig) -> Self {
        Self {
            config,
            tracks: Vec::new(),
            next_id: 1,
        }
    }

    pub fn mahalanobis_sq(track: &Track, meas: [f64; 3]) -> f64 {
        (0..3)
            .map(|i| {
                let d = meas[i] - track.pos[i];
                d * d / track.cov_diag[i].max(1e-6)
            })
            .sum()
    }

    pub fn step(&mut self, detections: &[[f64; 3]], dt: f64) -> Result<(), JpdaError> {
        if !dt.is_finite() || dt < 0.0 {
            return Err(JpdaError::InvalidInput);
        }
        for &d in detections {
            validate_vec3(d)?;
        }
        for t in &mut self.tracks {
            for i in 0..3 {
                t.pos[i] += t.vel[i] * dt;
                t.cov_diag[i] += self.config.process_noise * dt;
            }
        }
        let mut used = vec![false; detections.len()];
        for t in &mut self.tracks {
            let best = detections
                .iter()
                .enumerate()
                .filter(|(idx, _)| !used[*idx])
                .map(|(idx, &d)| (idx, Self::mahalanobis_sq(t, d)))
                .filter(|&(_, m)| m <= self.config.gate_threshold)
                .min_by(|a, b| a.1.total_cmp(&b.1));
            if let Some((idx, _)) = best {
                used[idx] = true;
                let d = detections[idx];
                for i in 0..3 {
                    if dt > 0.0 {
                        t.vel[i] = 0.5 * t.vel[i] + 0.5 * (d[i] - t.pos[i]) / dt;
                    }
                    t.pos[i] = d[i];
                    t.cov_diag[i] = 1.0;
                }
                t.hits += 1;
                t.misses = 0;
                if t.hits >= self.config.confirm_hits {
                    t.state = TrackState::Confirmed;
                }
            } else {
                t.misses += 1;
                if t.state == TrackState::Confirmed {
                    t.state = TrackState::Coasted;
                }
            }
        }
        self.tracks
            .retain(|t| t.misses <= self.config.max_coast_misses);
        for (idx, &d) in detections.iter().enumerate() {
            if !used[idx] {
                self.tracks.push(Track {
                    id: self.next_id,
                    pos: d,
                    vel: [0.0; 3],
                    cov_diag: [1.0; 3],
                    state: TrackState::Tentative,
                    hits: 1,
                    misses: 0,
                });
                self.next_id += 1;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_non_finite_inputs() {
        let mut tracker = JpdaTracker::new(JpdaConfig::default());
        assert_eq!(
            tracker.step(&[[f64::NAN, 0.0, 0.0]], 0.1),
            Err(JpdaError::InvalidInput)
        );
        assert_eq!(
            tracker.step(&[[0.0, 0.0, 0.0]], f64::INFINITY),
            Err(JpdaError::InvalidInput)
        );
    }

    #[test]
    fn confirms_coasts_and_deletes_track() {
        let cfg = JpdaConfig {
            confirm_hits: 2,
            max_coast_misses: 1,
            ..Default::default()
        };
        let mut tracker = JpdaTracker::new(cfg);
        tracker.step(&[[1.0, 0.0, 0.0]], 0.1).unwrap();
        assert_eq!(tracker.tracks[0].state, TrackState::Tentative);
        tracker.step(&[[1.1, 0.0, 0.0]], 0.1).unwrap();
        assert_eq!(tracker.tracks[0].state, TrackState::Confirmed);
        tracker.step(&[], 0.1).unwrap();
        assert_eq!(tracker.tracks[0].state, TrackState::Coasted);
        tracker.step(&[], 0.1).unwrap();
        assert!(tracker.tracks.is_empty());
    }

    #[test]
    fn out_of_gate_spawns_new_track() {
        let mut tracker = JpdaTracker::new(JpdaConfig::default());
        tracker.step(&[[0.0, 0.0, 0.0]], 0.1).unwrap();
        tracker.step(&[[100.0, 0.0, 0.0]], 0.1).unwrap();
        assert_eq!(tracker.tracks.len(), 2);
    }
}
