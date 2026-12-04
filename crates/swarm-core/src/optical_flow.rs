//! Lucas-Kanade optical flow and ego-velocity estimation for 2D grayscale frames.

use std::fmt;

/// 2D optical flow displacement vector in pixels per frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlowVector {
    pub dx: f32,
    pub dy: f32,
}

/// Configuration for window-based Lucas-Kanade optical flow.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlowConfig {
    pub window_radius: usize,
    pub min_determinant: f32,
}

impl Default for FlowConfig {
    fn default() -> Self {
        Self {
            window_radius: 2,
            min_determinant: 1e-4,
        }
    }
}

/// Errors returned by optical flow operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OpticalFlowError {
    InvalidDimensions,
    BufferLengthMismatch,
    NonPositiveParameter,
}

impl fmt::Display for OpticalFlowError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDimensions => write!(f, "frame dimensions must be at least 3x3"),
            Self::BufferLengthMismatch => write!(f, "frame buffer length does not match width * height"),
            Self::NonPositiveParameter => write!(f, "focal length, altitude, and dt must be positive"),
        }
    }
}

impl std::error::Error for OpticalFlowError {}

/// Estimates dense Lucas-Kanade optical flow between two grayscale frames.
pub fn estimate_flow_lucas_kanade(
    prev: &[f32],
    curr: &[f32],
    width: usize,
    height: usize,
    config: FlowConfig,
) -> Result<Vec<FlowVector>, OpticalFlowError> {
    if width < 3 || height < 3 {
        return Err(OpticalFlowError::InvalidDimensions);
    }
    if prev.len() != width * height || curr.len() != width * height {
        return Err(OpticalFlowError::BufferLengthMismatch);
    }
    let mut flow = vec![FlowVector { dx: 0.0, dy: 0.0 }; width * height];
    let r = config.window_radius.max(1);
    for y in 1..height - 1 {
        for x in 1..width - 1 {
            let (mut sxx, mut syy, mut sxy, mut sxt, mut syt) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
            let y0 = y.saturating_sub(r).max(1);
            let y1 = (y + r).min(height - 2);
            let x0 = x.saturating_sub(r).max(1);
            let x1 = (x + r).min(width - 2);
            for wy in y0..=y1 {
                for wx in x0..=x1 {
                    let idx = wy * width + wx;
                    let ix = 0.5 * (prev[idx + 1] - prev[idx - 1]);
                    let iy = 0.5 * (prev[idx + width] - prev[idx - width]);
                    let it = curr[idx] - prev[idx];
                    sxx += ix * ix;
                    syy += iy * iy;
                    sxy += ix * iy;
                    sxt += ix * it;
                    syt += iy * it;
                }
            }
            let det = sxx * syy - sxy * sxy;
            if det.abs() >= config.min_determinant {
                flow[y * width + x] = FlowVector {
                    dx: (-syy * sxt + sxy * syt) / det,
                    dy: (sxy * sxt - sxx * syt) / det,
                };
            }
        }
    }
    Ok(flow)
}

/// Computes the mean flow vector across a flow field.
pub fn average_flow(flow: &[FlowVector]) -> FlowVector {
    if flow.is_empty() {
        return FlowVector { dx: 0.0, dy: 0.0 };
    }
    let (mut sx, mut sy) = (0.0f32, 0.0f32);
    for v in flow {
        sx += v.dx;
        sy += v.dy;
    }
    let n = flow.len() as f32;
    FlowVector {
        dx: sx / n,
        dy: sy / n,
    }
}

/// Estimates 2D ground ego-velocity (m/s) from mean pixel flow, altitude (m), focal length (px), and dt (s).
pub fn estimate_ego_velocity(
    mean_flow: FlowVector,
    altitude_m: f32,
    focal_length_px: f32,
    dt_s: f32,
) -> Result<(f32, f32), OpticalFlowError> {
    if altitude_m <= 0.0 || focal_length_px <= 0.0 || dt_s <= 0.0 {
        return Err(OpticalFlowError::NonPositiveParameter);
    }
    let scale = altitude_m / (focal_length_px * dt_s);
    Ok((-mean_flow.dx * scale, -mean_flow.dy * scale))
}
