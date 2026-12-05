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
