//! Micro-XRCE-DDS PX4 trajectory setpoint and vehicle status adapter.

use crate::vec3::Vec3;

/// PX4 vehicle arming state mapped from `vehicle_status.arming_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ArmingState {
    Init = 0,
    Standby = 1,
    Armed = 2,
    StandbyError = 3,
    Shutdown = 4,
    InAirRestore = 5,
}

/// PX4 navigation state mapped from `vehicle_status.nav_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum NavState {
    Manual = 0,
    Altitude = 1,
    Position = 2,
    AutoMission = 3,
    AutoLoiter = 4,
    AutoRtl = 5,
    Offboard = 14,
    AutoLand = 18,
}

/// Snapshot of PX4 `vehicle_status` over Micro-XRCE-DDS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VehicleStatus {
    pub timestamp_us: u64,
    pub arming_state: ArmingState,
    pub nav_state: NavState,
    pub failsafe: bool,
    pub pre_flight_checks_pass: bool,
}
