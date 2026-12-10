//! Next sector only after the vehicle is inside the capture radius.

/// Current pose, the target being worked, and the capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HandoffInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub radius_m: f64,
}

/// Whether to leave the current target, and the chosen sector if so.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HandoffOutput {
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub score: Option<f64>,
}
