//! Cursor on Target (CoT) XML event serializer for drones and tasks.

/// Geographic point for a CoT event.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CotPoint {
    pub lat: f64,
    pub lon: f64,
    pub hae: f64,
}

/// Minimal CoT XML event payload.
#[derive(Debug, Clone, PartialEq)]
pub struct CotEvent {
    pub uid: String,
    pub cot_type: String,
    pub time: String,
    pub stale: String,
    pub point: CotPoint,
    pub callsign: String,
    pub detail_note: Option<String>,
}
