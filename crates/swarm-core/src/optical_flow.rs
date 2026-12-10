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
            Self::BufferLengthMismatch => {
                write!(f, "frame buffer length does not match width * height")
            }
            Self::NonPositiveParameter => {
                write!(f, "focal length, altitude, and dt must be positive")
            }
        }
    }
}

impl std::error::Error for OpticalFlowError {}

/// Estimates dense Lucas-Kanade optical flow between two grayscale frames.
///
/// Returns `None` for border pixels and pixels whose structure-tensor
/// determinant is below `config.min_determinant`.
pub fn estimate_flow_lucas_kanade(
    prev: &[f32],
    curr: &[f32],
    width: usize,
    height: usize,
    config: FlowConfig,
) -> Result<Vec<Option<FlowVector>>, OpticalFlowError> {
    if !config.min_determinant.is_finite() || config.min_determinant <= 0.0 {
        return Err(OpticalFlowError::NonPositiveParameter);
    }
    if width < 3 || height < 3 {
        return Err(OpticalFlowError::InvalidDimensions);
    }
    let pixel_count = width
        .checked_mul(height)
        .ok_or(OpticalFlowError::InvalidDimensions)?;
    if prev.len() != pixel_count || curr.len() != pixel_count {
        return Err(OpticalFlowError::BufferLengthMismatch);
    }
    let mut flow = vec![None; pixel_count];
    let r = config.window_radius.max(1);
    for y in 1..height - 1 {
        for x in 1..width - 1 {
            let (mut sxx, mut syy, mut sxy, mut sxt, mut syt) =
                (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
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
                flow[y * width + x] = Some(FlowVector {
                    dx: (-syy * sxt + sxy * syt) / det,
                    dy: (sxy * sxt - sxx * syt) / det,
                });
            }
        }
    }
    Ok(flow)
}

/// Computes the mean flow vector across valid estimates in a flow field.
pub fn average_flow(flow: &[Option<FlowVector>]) -> FlowVector {
    let (mut sx, mut sy, mut count) = (0.0f32, 0.0f32, 0usize);
    for v in flow.iter().flatten() {
        sx += v.dx;
        sy += v.dy;
        count += 1;
    }
    if count == 0 {
        return FlowVector { dx: 0.0, dy: 0.0 };
    }
    let n = count as f32;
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
    if !altitude_m.is_finite()
        || !focal_length_px.is_finite()
        || !dt_s.is_finite()
        || !mean_flow.dx.is_finite()
        || !mean_flow.dy.is_finite()
        || altitude_m <= 0.0
        || focal_length_px <= 0.0
        || dt_s <= 0.0
    {
        return Err(OpticalFlowError::NonPositiveParameter);
    }
    let scale = altitude_m / (focal_length_px * dt_s);
    Ok((-mean_flow.dx * scale, -mean_flow.dy * scale))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn static_frames_produce_zero_flow() {
        let frame = vec![0.5; 25];
        let flow = estimate_flow_lucas_kanade(&frame, &frame, 5, 5, FlowConfig::default()).unwrap();
        assert_eq!(flow.len(), 25);
        let mean = average_flow(&flow);
        assert!(mean.dx.abs() < 1e-6 && mean.dy.abs() < 1e-6);
    }

    #[test]
    fn shifted_gradient_yields_expected_flow_sign() {
        let (w, h) = (7, 7);
        let mut prev = vec![0.0; w * h];
        let mut curr = vec![0.0; w * h];
        for y in 0..h {
            for x in 0..w {
                let fx = x as f32;
                let fy = y as f32;
                prev[y * w + x] = (fx * 0.5).sin() + (fy * 0.5).cos();
                curr[y * w + x] = ((fx - 0.25) * 0.5).sin() + (fy * 0.5).cos();
            }
        }
        let flow = estimate_flow_lucas_kanade(&prev, &curr, w, h, FlowConfig::default()).unwrap();
        let center = flow[3 * w + 3].expect("center pixel should have valid flow");
        assert!(center.dx > 0.1);
        assert!(center.dy.abs() < 0.1);
    }

    #[test]
    fn ego_velocity_and_validation_work() {
        let (vx, vy) =
            estimate_ego_velocity(FlowVector { dx: 2.0, dy: -1.0 }, 10.0, 500.0, 0.1).unwrap();
        assert!((vx - (-0.4)).abs() < 1e-5);
        assert!((vy - 0.2).abs() < 1e-5);
        assert_eq!(
            estimate_flow_lucas_kanade(&[0.0; 4], &[0.0; 4], 2, 2, FlowConfig::default()),
            Err(OpticalFlowError::InvalidDimensions)
        );
        assert_eq!(
            estimate_ego_velocity(FlowVector { dx: 0.0, dy: 0.0 }, 0.0, 500.0, 0.1),
            Err(OpticalFlowError::NonPositiveParameter)
        );
    }

    #[test]
    fn average_flow_excludes_border_and_low_texture_pixels() {
        let (w, h) = (30, 30);
        let mut prev = vec![0.0f32; w * h];
        let mut curr = vec![0.0f32; w * h];
        for y in 0..h {
            for x in 0..w {
                let (fx, fy) = (x as f32, y as f32);
                prev[y * w + x] = (0.4 * fx).sin() + (0.35 * fy).cos();
                curr[y * w + x] = (0.4 * (fx - 0.3)).sin() + (0.35 * fy).cos();
            }
        }
        let flow = estimate_flow_lucas_kanade(&prev, &curr, w, h, FlowConfig::default()).unwrap();
        let mean = average_flow(&flow);
        assert!(
            (mean.dx - 0.3078).abs() < 0.01,
            "border pixels biased mean dx: {}",
            mean.dx
        );
        let (vx, _) = estimate_ego_velocity(mean, 10.0, 100.0, 0.1).unwrap();
        assert!((vx - (-0.308)).abs() < 0.01, "biased vx: {}", vx);

        // Zero out right half to create low-texture region.
        for y in 0..h {
            for x in (w / 2)..w {
                prev[y * w + x] = 0.0;
                curr[y * w + x] = 0.0;
            }
        }
        let flow_half =
            estimate_flow_lucas_kanade(&prev, &curr, w, h, FlowConfig::default()).unwrap();
        let mean_half = average_flow(&flow_half);
        assert!(
            mean_half.dx > 0.20,
            "low-texture pixels biased mean dx: {}",
            mean_half.dx
        );
    }

    #[test]
    fn lucas_kanade_rejects_invalid_min_determinant_and_overflow() {
        let frame = vec![0.0f32; 9];
        for bad in [0.0, -1.0, f32::NAN, f32::INFINITY] {
            let cfg = FlowConfig {
                min_determinant: bad,
                ..FlowConfig::default()
            };
            assert_eq!(
                estimate_flow_lucas_kanade(&frame, &frame, 3, 3, cfg),
                Err(OpticalFlowError::NonPositiveParameter)
            );
        }
        assert_eq!(
            estimate_flow_lucas_kanade(&frame, &frame, usize::MAX, 3, FlowConfig::default()),
            Err(OpticalFlowError::InvalidDimensions)
        );
    }

    #[test]
    fn ego_velocity_rejects_non_finite_parameters() {
        let flow = FlowVector { dx: 1.0, dy: 1.0 };
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(
                estimate_ego_velocity(flow, bad, 500.0, 0.1),
                Err(OpticalFlowError::NonPositiveParameter)
            );
            assert_eq!(
                estimate_ego_velocity(flow, 10.0, bad, 0.1),
                Err(OpticalFlowError::NonPositiveParameter)
            );
            assert_eq!(
                estimate_ego_velocity(flow, 10.0, 500.0, bad),
                Err(OpticalFlowError::NonPositiveParameter)
            );
        }
        let nan_flow = FlowVector {
            dx: f32::NAN,
            dy: 0.0,
        };
        let inf_flow = FlowVector {
            dx: 0.0,
            dy: f32::INFINITY,
        };
        assert_eq!(
            estimate_ego_velocity(nan_flow, 10.0, 500.0, 0.1),
            Err(OpticalFlowError::NonPositiveParameter)
        );
        assert_eq!(
            estimate_ego_velocity(inf_flow, 10.0, 500.0, 0.1),
            Err(OpticalFlowError::NonPositiveParameter)
        );
    }
}
