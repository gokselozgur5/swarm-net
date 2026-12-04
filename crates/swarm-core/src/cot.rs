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

fn escape_xml(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for ch in input.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

impl CotEvent {
    /// Serializes this event into a CoT XML string.
    pub fn to_xml(&self) -> String {
        let note_xml = match &self.detail_note {
            Some(note) => format!("<remarks>{}</remarks>", escape_xml(note)),
            None => String::new(),
        };
        format!(
            "<event version=\"2.0\" uid=\"{}\" type=\"{}\" how=\"m-g\" time=\"{}\" start=\"{}\" stale=\"{}\">\
            <point lat=\"{:.6}\" lon=\"{:.6}\" hae=\"{:.2}\" ce=\"9999999\" le=\"9999999\"/>\
            <detail><contact callsign=\"{}\"/>{}</detail></event>",
            escape_xml(&self.uid),
            escape_xml(&self.cot_type),
            escape_xml(&self.time),
            escape_xml(&self.time),
            escape_xml(&self.stale),
            self.point.lat,
            self.point.lon,
            self.point.hae,
            escape_xml(&self.callsign),
            note_xml,
        )
    }
}

impl CotEvent {
    /// Builds a CoT event for a drone position update.
    pub fn drone(uid: &str, callsign: &str, point: CotPoint, time: &str, stale: &str) -> Self {
        Self {
            uid: uid.to_string(),
            cot_type: "a-f-A-M-F-Q".to_string(),
            time: time.to_string(),
            stale: stale.to_string(),
            point,
            callsign: callsign.to_string(),
            detail_note: None,
        }
    }

    /// Builds a CoT event for a swarm task marker.
    pub fn task(
        uid: &str,
        callsign: &str,
        point: CotPoint,
        time: &str,
        stale: &str,
        note: &str,
    ) -> Self {
        Self {
            uid: uid.to_string(),
            cot_type: "b-m-p-s-p-i".to_string(),
            time: time.to_string(),
            stale: stale.to_string(),
            point,
            callsign: callsign.to_string(),
            detail_note: Some(note.to_string()),
        }
    }
}
