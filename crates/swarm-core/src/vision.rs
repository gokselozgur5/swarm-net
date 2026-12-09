//! Vision detection handoff and nearest-drone tasking.

use crate::vec3::Vec3;

/// A target detection produced by an onboard vision pipeline.
#[derive(Debug, Clone, PartialEq)]
pub struct Detection {
    pub id: u64,
    pub label: String,
    pub confidence: f64,
    pub position: Vec3,
}

/// A drone candidate eligible for vision handoff tasking.
#[derive(Debug, Clone, PartialEq)]
pub struct DroneCandidate {
    pub drone_id: u32,
    pub position: Vec3,
    pub available: bool,
}

/// Assignment pairing a vision detection with the selected drone.
#[derive(Debug, Clone, PartialEq)]
pub struct HandoffTask {
    pub detection_id: u64,
    pub drone_id: u32,
    pub distance: f64,
    pub target: Vec3,
}

fn euclidean_distance(a: &Vec3, b: &Vec3) -> f64 {
    let dx = a.x - b.x;
    let dy = a.y - b.y;
    let dz = a.z - b.z;
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn is_finite_vec3(v: &Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// Select the nearest available drone to `target`.
pub fn select_nearest_drone(target: &Vec3, candidates: &[DroneCandidate]) -> Option<(u32, f64)> {
    if !is_finite_vec3(target) {
        return None;
    }
    candidates
        .iter()
        .filter(|c| c.available && is_finite_vec3(&c.position))
        .map(|c| (c.drone_id, euclidean_distance(target, &c.position)))
        .min_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.0.cmp(&b.0)))
}

/// Assign a single detection to the nearest available drone above `min_confidence`.
pub fn handoff_detection(
    detection: &Detection,
    candidates: &[DroneCandidate],
    min_confidence: f64,
) -> Option<HandoffTask> {
    if !detection.confidence.is_finite()
        || !(detection.confidence >= min_confidence)
        || !is_finite_vec3(&detection.position)
    {
        return None;
    }
    let (drone_id, distance) = select_nearest_drone(&detection.position, candidates)?;
    Some(HandoffTask {
        detection_id: detection.id,
        drone_id,
        distance,
        target: detection.position,
    })
}

/// Assign multiple detections to distinct available drones, highest confidence first.
pub fn batch_handoff(
    detections: &[Detection],
    candidates: &[DroneCandidate],
    min_confidence: f64,
) -> Vec<HandoffTask> {
    let mut ordered: Vec<&Detection> = detections
        .iter()
        .filter(|d| d.confidence >= min_confidence)
        .collect();
    ordered.sort_by(|a, b| b.confidence.total_cmp(&a.confidence));

    let mut pool: Vec<DroneCandidate> = candidates.to_vec();
    let mut tasks = Vec::new();
    for det in ordered {
        if let Some(task) = handoff_detection(det, &pool, min_confidence) {
            if let Some(used) = pool.iter_mut().find(|c| c.drone_id == task.drone_id) {
                used.available = false;
            }
            tasks.push(task);
        }
    }
    tasks
}

#[cfg(test)]
mod tests {
    use super::*;

    fn drone(id: u32, x: f64, y: f64, available: bool) -> DroneCandidate {
        DroneCandidate {
            drone_id: id,
            position: Vec3::new(x, y, 0.0),
            available,
        }
    }

    fn det(id: u64, conf: f64, x: f64, y: f64) -> Detection {
        Detection {
            id,
            label: "target".to_string(),
            confidence: conf,
            position: Vec3::new(x, y, 0.0),
        }
    }

    #[test]
    fn selects_nearest_available_drone() {
        let candidates = vec![
            drone(1, 0.0, 0.0, false),
            drone(2, 10.0, 0.0, true),
            drone(3, 3.0, 4.0, true),
        ];
        let task = handoff_detection(&det(10, 0.9, 0.0, 0.0), &candidates, 0.5).unwrap();
        assert_eq!(task.drone_id, 3);
        assert!((task.distance - 5.0).abs() < 1e-9);
    }

    #[test]
    fn filters_low_confidence_detection() {
        let candidates = vec![drone(1, 0.0, 0.0, true)];
        assert!(handoff_detection(&det(11, 0.4, 0.0, 0.0), &candidates, 0.5).is_none());
    }

    #[test]
    fn rejects_nan_confidence_and_non_finite_target() {
        let candidates = vec![drone(1, 0.0, 0.0, true)];
        assert!(handoff_detection(&det(12, f64::NAN, 0.0, 0.0), &candidates, 0.5).is_none());
        assert!(handoff_detection(&det(13, 0.9, f64::NAN, 0.0), &candidates, 0.5).is_none());
    }

    #[test]
    fn rejects_nan_threshold_consistently_across_single_and_batch() {
        let candidates = vec![drone(1, 0.0, 0.0, true)];
        let valid = det(14, 0.9, 1.0, 0.0);
        let nan_det = det(7, f64::NAN, 1.0, 0.0);
        assert!(handoff_detection(&valid, &candidates, f64::NAN).is_none());
        assert!(batch_handoff(&[valid], &candidates, f64::NAN).is_empty());
        assert!(batch_handoff(&[nan_det], &candidates, 0.7).is_empty());
    }

    #[test]
    fn batch_handoff_assigns_distinct_drones_by_confidence() {
        let candidates = vec![drone(1, 0.0, 0.0, true), drone(2, 10.0, 0.0, true)];
        let detections = vec![det(1, 0.7, 1.0, 0.0), det(2, 0.95, 0.5, 0.0)];
        let tasks = batch_handoff(&detections, &candidates, 0.5);
        assert_eq!(tasks.len(), 2);
        assert_eq!(tasks[0].detection_id, 2);
        assert_eq!(tasks[0].drone_id, 1);
        assert_eq!(tasks[1].detection_id, 1);
        assert_eq!(tasks[1].drone_id, 2);
    }

    #[test]
    fn batch_handoff_deduplicates_repeated_drone_ids() {
        let candidates = vec![
            drone(1, 100.0, 0.0, true),
            drone(1, 0.0, 0.0, true),
            drone(2, 50.0, 0.0, true),
        ];
        let detections = vec![det(1, 0.9, 0.0, 0.0), det(2, 0.8, 1.0, 0.0)];
        let tasks = batch_handoff(&detections, &candidates, 0.5);
        assert_eq!(tasks.len(), 2);
        assert_eq!(tasks[0].drone_id, 1);
        assert_eq!(tasks[1].drone_id, 2);

        let stale_first = vec![
            drone(1, 100.0, 0.0, false),
            drone(1, 0.0, 0.0, true),
            drone(2, 50.0, 0.0, true),
        ];
        let tasks = batch_handoff(&detections, &stale_first, 0.5);
        assert_eq!(tasks.len(), 2);
        assert_eq!(tasks[0].drone_id, 1);
        assert_eq!(tasks[1].drone_id, 2);
    }
}
