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
