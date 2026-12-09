//! Rotor fault control allocation and degraded hover decisions for multirotors.

/// Errors returned by rotor fault configuration and allocation checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RotorFaultError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    InvalidMask(&'static str),
}

/// Supported multirotor airframe geometries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AirframeType {
    QuadX,
    HexX,
}

/// Flight control recovery mode selected for the current rotor health state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultRecoveryMode {
    Nominal,
    DegradedHover,
    ControlledSpinDescent,
    Unrecoverable,
}

/// Physical airframe and safety limits for rotor fault control allocation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RotorConfig {
    pub airframe: AirframeType,
    pub arm_length_m: f64,
    pub yaw_torque_coeff: f64,
    pub max_rotor_thrust_n: f64,
    pub min_rotor_thrust_n: f64,
    pub hover_thrust_n: f64,
    pub min_hover_margin: f64,
    pub max_attitude_residual_nm: f64,
    pub spin_descent_rate_mps: f64,
}

impl AirframeType {
    /// Returns the total physical rotor count for this airframe.
    pub const fn rotor_count(self) -> usize {
        match self {
            Self::QuadX => 4,
            Self::HexX => 6,
        }
    }

    /// Returns the bitmask with all rotors healthy.
    pub const fn full_mask(self) -> u8 {
        match self {
            Self::QuadX => 0b00_1111,
            Self::HexX => 0b11_1111,
        }
    }
}

impl Default for RotorConfig {
    fn default() -> Self {
        Self {
            airframe: AirframeType::HexX,
            arm_length_m: 0.35,
            yaw_torque_coeff: 0.02,
            max_rotor_thrust_n: 12.0,
            min_rotor_thrust_n: 0.3,
            hover_thrust_n: 28.0,
            min_hover_margin: 1.05,
            max_attitude_residual_nm: 0.15,
            spin_descent_rate_mps: 1.8,
        }
    }
}

impl RotorConfig {
    /// Validates physical rotor bounds, hover weight, and safety margins.
    pub fn validate(&self) -> Result<(), RotorFaultError> {
        let vals = [
            self.arm_length_m,
            self.yaw_torque_coeff,
            self.max_rotor_thrust_n,
            self.min_rotor_thrust_n,
            self.hover_thrust_n,
            self.min_hover_margin,
            self.max_attitude_residual_nm,
            self.spin_descent_rate_mps,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(RotorFaultError::InvalidConfig(
                "config fields must be finite",
            ));
        }
        if self.arm_length_m <= 0.0
            || self.yaw_torque_coeff <= 0.0
            || self.max_rotor_thrust_n <= 0.0
            || self.min_rotor_thrust_n < 0.0
            || self.min_rotor_thrust_n >= self.max_rotor_thrust_n
        {
            return Err(RotorFaultError::InvalidConfig(
                "invalid thrust or geometry limits",
            ));
        }
        if self.hover_thrust_n <= 0.0
            || self.min_hover_margin < 1.0
            || self.max_attitude_residual_nm < 0.0
            || self.spin_descent_rate_mps <= 0.0
        {
            return Err(RotorFaultError::InvalidConfig(
                "invalid hover or safety thresholds",
            ));
        }
        Ok(())
    }
}

/// Desired body-frame wrench: collective thrust (N) and roll/pitch/yaw torques (N*m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WrenchCommand {
    pub thrust_n: f64,
    pub roll_nm: f64,
    pub pitch_nm: f64,
    pub yaw_nm: f64,
}

/// Bitmask tracking operational status for up to six airframe rotors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RotorHealthMask {
    airframe: AirframeType,
    mask: u8,
}

impl RotorHealthMask {
    /// Builds a validated health mask where bit `i` means rotor `i` is healthy.
    pub fn from_mask(airframe: AirframeType, mask: u8) -> Result<Self, RotorFaultError> {
        let full = airframe.full_mask();
        if mask & !full != 0 {
            return Err(RotorFaultError::InvalidMask(
                "mask sets bits outside airframe",
            ));
        }
        Ok(Self { airframe, mask })
    }

    /// Returns true if the indexed rotor is healthy.
    pub fn is_healthy(&self, idx: usize) -> bool {
        idx < self.airframe.rotor_count() && ((self.mask >> idx) & 1) == 1
    }

    /// Returns the number of healthy rotors.
    pub fn healthy_count(&self) -> usize {
        (self.mask & self.airframe.full_mask()).count_ones() as usize
    }

    /// Returns the underlying raw bitmask.
    pub const fn raw(&self) -> u8 {
        self.mask
    }
}

/// Control reallocation output and flight recovery decision.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AllocationResult {
    pub mode: FaultRecoveryMode,
    pub healthy_rotors: usize,
    pub rotor_thrusts_n: [f64; 6],
    pub achieved_wrench: WrenchCommand,
    pub attitude_residual_nm: f64,
    pub hover_margin_ratio: f64,
    pub recommended_descent_mps: f64,
    pub yaw_authority_lost: bool,
}

fn rotor_geometry(airframe: AirframeType, idx: usize) -> (f64, f64) {
    use std::f64::consts::{FRAC_PI_3, FRAC_PI_4, FRAC_PI_6};
    match airframe {
        AirframeType::QuadX => match idx {
            0 => (FRAC_PI_4, -1.0),
            1 => (-3.0 * FRAC_PI_4, -1.0),
            2 => (-FRAC_PI_4, 1.0),
            _ => (3.0 * FRAC_PI_4, 1.0),
        },
        AirframeType::HexX => {
            let angle = FRAC_PI_6 + (idx as f64) * FRAC_PI_3;
            let spin = if idx % 2 == 0 { 1.0 } else { -1.0 };
            (angle, spin)
        }
    }
}

/// Builds the 4x6 wrench mixer matrix `[thrust, roll, pitch, yaw]` for the airframe.
pub fn build_mixer_matrix(config: &RotorConfig) -> [[f64; 6]; 4] {
    let mut m = [[0.0; 6]; 4];
    for i in 0..config.airframe.rotor_count() {
        let (angle, spin) = rotor_geometry(config.airframe, i);
        m[0][i] = 1.0;
        m[1][i] = -config.arm_length_m * angle.sin();
        m[2][i] = config.arm_length_m * angle.cos();
        m[3][i] = spin * config.yaw_torque_coeff;
    }
    m
}

/// Computes the realized body wrench from a per-rotor thrust vector.
pub fn compute_achieved_wrench(
    mixer: &[[f64; 6]; 4],
    thrusts: &[f64; 6],
    count: usize,
) -> WrenchCommand {
    let mut w = [0.0; 4];
    for row in 0..4 {
        for i in 0..count {
            w[row] += mixer[row][i] * thrusts[i];
        }
    }
    WrenchCommand {
        thrust_n: w[0],
        roll_nm: w[1],
        pitch_nm: w[2],
        yaw_nm: w[3],
    }
}

fn solve_linear_system(mut a: [[f64; 4]; 4], mut b: [f64; 4], dim: usize) -> Option<[f64; 4]> {
    for col in 0..dim {
        let mut pivot = col;
        let mut max_val = a[col][col].abs();
        for row in (col + 1)..dim {
            if a[row][col].abs() > max_val {
                max_val = a[row][col].abs();
                pivot = row;
            }
        }
        if max_val < 1e-9 {
            return None;
        }
        if pivot != col {
            a.swap(col, pivot);
            b.swap(col, pivot);
        }
        let inv = 1.0 / a[col][col];
        for row in (col + 1)..dim {
            let factor = a[row][col] * inv;
            for k in col..dim {
                a[row][k] -= factor * a[col][k];
            }
            b[row] -= factor * b[col];
        }
    }
    let mut x = [0.0; 4];
    for i in (0..dim).rev() {
        let mut sum = b[i];
        for j in (i + 1)..dim {
            sum -= a[i][j] * x[j];
        }
        x[i] = sum / a[i][i];
    }
    Some(x)
}

fn build_gram(mixer: &[[f64; 6]; 4], free: &[bool; 6], count: usize, dof: usize) -> [[f64; 4]; 4] {
    let mut g = [[0.0; 4]; 4];
    for r in 0..dof {
        for c in 0..dof {
            for i in 0..count {
                if free[i] {
                    g[r][c] += mixer[r][i] * mixer[c][i];
                }
            }
        }
    }
    g
}

fn remaining_wrench(
    mixer: &[[f64; 6]; 4],
    mask: RotorHealthMask,
    free: &[bool; 6],
    thrusts: &[f64; 6],
    target: [f64; 4],
    count: usize,
    dof: usize,
) -> [f64; 4] {
    let mut rem = target;
    for r in 0..dof {
        for i in 0..count {
            if mask.is_healthy(i) && !free[i] {
                rem[r] -= mixer[r][i] * thrusts[i];
            }
        }
    }
    rem
}

fn solve_bounded_allocation(
    config: &RotorConfig,
    mixer: &[[f64; 6]; 4],
    mask: RotorHealthMask,
    target: [f64; 4],
    dof: usize,
) -> Option<[f64; 6]> {
    let count = config.airframe.rotor_count();
    let mut thrusts = [0.0; 6];
    let mut free = [false; 6];
    for i in 0..count {
        free[i] = mask.is_healthy(i);
    }
    for iter in 0..count {
        let rem = remaining_wrench(mixer, mask, &free, &thrusts, target, count, dof);
        let mut gram = build_gram(mixer, &free, count, dof);
        let lambda = match solve_linear_system(gram, rem, dof) {
            Some(l) => l,
            None if iter == 0 => return None,
            None => {
                for d in 0..dof {
                    gram[d][d] += 1e-6;
                }
                match solve_linear_system(gram, rem, dof) {
                    Some(l) => l,
                    None => return Some(thrusts),
                }
            }
        };
        let mut worst: Option<(usize, f64, f64)> = None;
        for i in 0..count {
            if !free[i] {
                continue;
            }
            let u: f64 = (0..dof).map(|r| mixer[r][i] * lambda[r]).sum();
            thrusts[i] = u.clamp(config.min_rotor_thrust_n, config.max_rotor_thrust_n);
            let viol = (u - thrusts[i]).abs();
            if viol > 1e-6 && worst.map_or(true, |w| viol > w.1) {
                worst = Some((i, viol, thrusts[i]));
            }
        }
        match worst {
            Some((idx, _, clamped)) => {
                thrusts[idx] = clamped;
                free[idx] = false;
            }
            None => return Some(thrusts),
        }
    }
    Some(thrusts)
}

fn attitude_residual_nm(desired: WrenchCommand, achieved: WrenchCommand) -> f64 {
    let dr = achieved.roll_nm - desired.roll_nm;
    let dp = achieved.pitch_nm - desired.pitch_nm;
    (dr * dr + dp * dp).sqrt()
}

fn build_result(
    mode: FaultRecoveryMode,
    healthy_rotors: usize,
    rotor_thrusts_n: [f64; 6],
    achieved_wrench: WrenchCommand,
    desired: WrenchCommand,
    hover_margin_ratio: f64,
    recommended_descent_mps: f64,
    yaw_authority_lost: bool,
) -> AllocationResult {
    AllocationResult {
        mode,
        healthy_rotors,
        rotor_thrusts_n,
        achieved_wrench,
        attitude_residual_nm: attitude_residual_nm(desired, achieved_wrench),
        hover_margin_ratio,
        recommended_descent_mps,
        yaw_authority_lost,
    }
}

/// Evaluates rotor health and reallocates thrust/torques across healthy rotors.
pub fn evaluate_rotor_fault(
    config: &RotorConfig,
    mask: RotorHealthMask,
    desired: WrenchCommand,
) -> Result<AllocationResult, RotorFaultError> {
    config.validate()?;
    if mask.airframe != config.airframe {
        return Err(RotorFaultError::InvalidMask(
            "mask airframe does not match config",
        ));
    }
    let w = [
        desired.thrust_n,
        desired.roll_nm,
        desired.pitch_nm,
        desired.yaw_nm,
    ];
    if w.iter().any(|v| !v.is_finite()) || desired.thrust_n < 0.0 {
        return Err(RotorFaultError::NonFiniteInput);
    }
    let count = config.airframe.rotor_count();
    let healthy = mask.healthy_count();
    let mixer = build_mixer_matrix(config);
    let margin = (healthy as f64 * config.max_rotor_thrust_n) / config.hover_thrust_n;
    if healthy == count {
        let thrusts = solve_bounded_allocation(config, &mixer, mask, w, 4)
            .unwrap_or([config.min_rotor_thrust_n; 6]);
        let ach = compute_achieved_wrench(&mixer, &thrusts, count);
        return Ok(build_result(
            FaultRecoveryMode::Nominal,
            healthy,
            thrusts,
            ach,
            desired,
            margin,
            0.0,
            false,
        ));
    }
    let ref_w = [config.hover_thrust_n, 0.0, 0.0, 0.0];
    let ref_cmd = WrenchCommand {
        thrust_n: config.hover_thrust_n,
        roll_nm: 0.0,
        pitch_nm: 0.0,
        yaw_nm: 0.0,
    };
    if let Some(ref_thrusts) = solve_bounded_allocation(config, &mixer, mask, ref_w, 4) {
        let ref_ach = compute_achieved_wrench(&mixer, &ref_thrusts, count);
        let att_res = attitude_residual_nm(ref_cmd, ref_ach);
        let yaw_res = ref_ach.yaw_nm.abs();
        let thrust_ok = (ref_ach.thrust_n - config.hover_thrust_n).abs() <= 0.5;
        if margin >= config.min_hover_margin
            && att_res <= config.max_attitude_residual_nm
            && yaw_res <= config.max_attitude_residual_nm
            && thrust_ok
        {
            let thrusts =
                solve_bounded_allocation(config, &mixer, mask, w, 4).unwrap_or(ref_thrusts);
            let ach = compute_achieved_wrench(&mixer, &thrusts, count);
            return Ok(build_result(
                FaultRecoveryMode::DegradedHover,
                healthy,
                thrusts,
                ach,
                desired,
                margin,
                0.0,
                false,
            ));
        }
    }
    if let Some(ref_thrusts) = solve_bounded_allocation(config, &mixer, mask, ref_w, 3) {
        let ref_ach = compute_achieved_wrench(&mixer, &ref_thrusts, count);
        let att_res = attitude_residual_nm(ref_cmd, ref_ach);
        if att_res <= config.max_attitude_residual_nm
            && ref_ach.thrust_n >= 0.5 * config.hover_thrust_n
        {
            let thrusts =
                solve_bounded_allocation(config, &mixer, mask, w, 3).unwrap_or(ref_thrusts);
            let ach = compute_achieved_wrench(&mixer, &thrusts, count);
            return Ok(build_result(
                FaultRecoveryMode::ControlledSpinDescent,
                healthy,
                thrusts,
                ach,
                desired,
                margin,
                config.spin_descent_rate_mps,
                true,
            ));
        }
    }
    let zero_ach = WrenchCommand {
        thrust_n: 0.0,
        roll_nm: 0.0,
        pitch_nm: 0.0,
        yaw_nm: 0.0,
    };
    Ok(build_result(
        FaultRecoveryMode::Unrecoverable,
        healthy,
        [0.0; 6],
        zero_ach,
        desired,
        margin,
        config.spin_descent_rate_mps,
        true,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validates_config_and_health_masks() {
        let mut cfg = RotorConfig::default();
        assert!(cfg.validate().is_ok());
        cfg.arm_length_m = 0.0;
        assert_eq!(
            cfg.validate(),
            Err(RotorFaultError::InvalidConfig(
                "invalid thrust or geometry limits"
            ))
        );

        let bad_quad = RotorHealthMask::from_mask(AirframeType::QuadX, 0b01_0000);
        assert_eq!(
            bad_quad,
            Err(RotorFaultError::InvalidMask(
                "mask sets bits outside airframe"
            ))
        );

        let hex_mask = RotorHealthMask::from_mask(AirframeType::HexX, 0b11_1010).unwrap();
        assert_eq!(hex_mask.healthy_count(), 4);
        assert!(!hex_mask.is_healthy(0));
        assert!(hex_mask.is_healthy(1));
    }

    #[test]
    fn rejects_non_finite_or_negative_thrust() {
        let cfg = RotorConfig::default();
        let mask =
            RotorHealthMask::from_mask(AirframeType::HexX, AirframeType::HexX.full_mask()).unwrap();
        let bad = WrenchCommand {
            thrust_n: -1.0,
            roll_nm: 0.0,
            pitch_nm: 0.0,
            yaw_nm: 0.0,
        };
        assert_eq!(
            evaluate_rotor_fault(&cfg, mask, bad),
            Err(RotorFaultError::NonFiniteInput)
        );
        let nan_w = WrenchCommand {
            thrust_n: f64::NAN,
            roll_nm: 0.0,
            pitch_nm: 0.0,
            yaw_nm: 0.0,
        };
        assert_eq!(
            evaluate_rotor_fault(&cfg, mask, nan_w),
            Err(RotorFaultError::NonFiniteInput)
        );
    }

    #[test]
    fn hex_recovers_degraded_hover_under_single_and_opposed_faults() {
        let cfg = RotorConfig::default();
        let hover = WrenchCommand {
            thrust_n: cfg.hover_thrust_n,
            roll_nm: 0.0,
            pitch_nm: 0.0,
            yaw_nm: 0.0,
        };

        let full = RotorHealthMask::from_mask(AirframeType::HexX, 0b11_1111).unwrap();
        let nom = evaluate_rotor_fault(&cfg, full, hover).unwrap();
        assert_eq!(nom.mode, FaultRecoveryMode::Nominal);
        assert!(!nom.yaw_authority_lost);

        let single_fault = RotorHealthMask::from_mask(AirframeType::HexX, 0b11_1110).unwrap();
        let deg1 = evaluate_rotor_fault(&cfg, single_fault, hover).unwrap();
        assert_eq!(deg1.mode, FaultRecoveryMode::DegradedHover);
        assert_eq!(deg1.rotor_thrusts_n[0], 0.0);
        assert!(deg1.attitude_residual_nm <= cfg.max_attitude_residual_nm);

        let zero_idle = RotorConfig {
            min_rotor_thrust_n: 0.0,
            ..cfg
        };
        let exact = evaluate_rotor_fault(&zero_idle, single_fault, hover).unwrap();
        assert!(exact.attitude_residual_nm < 1e-6);

        let opposed_fault = RotorHealthMask::from_mask(AirframeType::HexX, 0b11_0110).unwrap();
        let deg2 = evaluate_rotor_fault(&cfg, opposed_fault, hover).unwrap();
        assert_eq!(deg2.mode, FaultRecoveryMode::ControlledSpinDescent);
        assert!(deg2.yaw_authority_lost);
        assert!((deg2.achieved_wrench.thrust_n - cfg.hover_thrust_n).abs() < 1e-4);

        let adjacent_fault = RotorHealthMask::from_mask(AirframeType::HexX, 0b11_1100).unwrap();
        let unrec_hex = evaluate_rotor_fault(&cfg, adjacent_fault, hover).unwrap();
        assert_eq!(unrec_hex.mode, FaultRecoveryMode::Unrecoverable);
    }

    #[test]
    fn quad_enters_controlled_spin_descent_or_unrecoverable() {
        let cfg = RotorConfig {
            airframe: AirframeType::QuadX,
            hover_thrust_n: 20.0,
            min_rotor_thrust_n: 0.2,
            ..RotorConfig::default()
        };
        let cmd = WrenchCommand {
            thrust_n: 20.0,
            roll_nm: 0.0,
            pitch_nm: 0.0,
            yaw_nm: 0.0,
        };

        let one_lost = RotorHealthMask::from_mask(AirframeType::QuadX, 0b1110).unwrap();
        let spin = evaluate_rotor_fault(&cfg, one_lost, cmd).unwrap();
        assert_eq!(spin.mode, FaultRecoveryMode::ControlledSpinDescent);
        assert!(spin.yaw_authority_lost);
        assert_eq!(spin.recommended_descent_mps, cfg.spin_descent_rate_mps);
        assert!(spin.attitude_residual_nm <= cfg.max_attitude_residual_nm);

        let two_lost = RotorHealthMask::from_mask(AirframeType::QuadX, 0b1010).unwrap();
        let unrec = evaluate_rotor_fault(&cfg, two_lost, cmd).unwrap();
        assert_eq!(unrec.mode, FaultRecoveryMode::Unrecoverable);
        assert_eq!(unrec.rotor_thrusts_n, [0.0; 6]);
    }

    #[test]
    fn rejects_health_mask_from_mismatched_airframe() {
        let quad_cfg = RotorConfig {
            airframe: AirframeType::QuadX,
            hover_thrust_n: 20.0,
            min_rotor_thrust_n: 0.2,
            ..RotorConfig::default()
        };
        let hex_mask = RotorHealthMask::from_mask(AirframeType::HexX, 0b11_1111).unwrap();
        let quad_cmd = WrenchCommand {
            thrust_n: 20.0,
            roll_nm: 0.0,
            pitch_nm: 0.0,
            yaw_nm: 0.0,
        };
        assert!(matches!(
            evaluate_rotor_fault(&quad_cfg, hex_mask, quad_cmd),
            Err(RotorFaultError::InvalidMask(_))
        ));

        let hex_cfg = RotorConfig::default();
        let quad_mask = RotorHealthMask::from_mask(AirframeType::QuadX, 0b1111).unwrap();
        let hex_cmd = WrenchCommand {
            thrust_n: hex_cfg.hover_thrust_n,
            roll_nm: 0.0,
            pitch_nm: 0.0,
            yaw_nm: 0.0,
        };
        assert!(matches!(
            evaluate_rotor_fault(&hex_cfg, quad_mask, hex_cmd),
            Err(RotorFaultError::InvalidMask(_))
        ));
    }

    #[test]
    fn healthy_airframe_saturates_without_changing_mode() {
        let cfg = RotorConfig::default();
        let mask = RotorHealthMask::from_mask(AirframeType::HexX, 0b11_1111).unwrap();
        let cases = [
            WrenchCommand {
                thrust_n: 28.0,
                roll_nm: 0.0,
                pitch_nm: 0.0,
                yaw_nm: 0.7,
            },
            WrenchCommand {
                thrust_n: 80.0,
                roll_nm: 0.0,
                pitch_nm: 0.0,
                yaw_nm: 0.0,
            },
            WrenchCommand {
                thrust_n: 0.0,
                roll_nm: 0.0,
                pitch_nm: 0.0,
                yaw_nm: 0.0,
            },
            WrenchCommand {
                thrust_n: 28.0,
                roll_nm: 8.0,
                pitch_nm: 0.0,
                yaw_nm: 0.0,
            },
        ];
        for cmd in cases {
            let res = evaluate_rotor_fault(&cfg, mask, cmd).unwrap();
            assert_eq!(res.mode, FaultRecoveryMode::Nominal);
            assert!(!res.yaw_authority_lost);
            assert_eq!(res.recommended_descent_mps, 0.0);
            assert!(res
                .rotor_thrusts_n
                .iter()
                .all(|&t| t >= cfg.min_rotor_thrust_n - 1e-6));
        }
        let yaw_res = evaluate_rotor_fault(&cfg, mask, cases[0]).unwrap();
        assert!(yaw_res.achieved_wrench.yaw_nm > 0.4);
    }
}
