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

/// Select the nearest available drone to `target`.
pub fn select_nearest_drone(
    target: &Vec3,
    candidates: &[DroneCandidate],
) -> Option<(u32, f64)> {
    candidates
        .iter()
        .filter(|c| c.available)
        .map(|c| (c.drone_id, euclidean_distance(target, &c.position)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
}

/// Assign a single detection to the nearest available drone above `min_confidence`.
pub fn handoff_detection(
    detection: &Detection,
    candidates: &[DroneCandidate],
    min_confidence: f64,
) -> Option<HandoffTask> {
    if detection.confidence < min_confidence {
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
