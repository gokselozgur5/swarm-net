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

/// PX4 `trajectory_setpoint` message in NED frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrajectorySetpoint {
    pub timestamp_us: u64,
    pub position_ned: [f32; 3],
    pub velocity_ned: [f32; 3],
    pub yaw_rad: f32,
}

/// PX4 `offboard_control_mode` heartbeat flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OffboardControlMode {
    pub timestamp_us: u64,
    pub position: bool,
    pub velocity: bool,
    pub acceleration: bool,
}

/// Adapter converting swarm-net ENU kinematics to PX4 Micro-XRCE-DDS NED messages.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UxrceAdapter {
    pub sys_id: u8,
}

impl UxrceAdapter {
    pub const fn new(sys_id: u8) -> Self {
        Self { sys_id }
    }

    /// Returns true when the vehicle is armed, in offboard mode, and healthy.
    pub fn is_offboard_ready(status: &VehicleStatus) -> bool {
        status.arming_state == ArmingState::Armed
            && status.nav_state == NavState::Offboard
            && !status.failsafe
            && status.pre_flight_checks_pass
    }

    /// Converts ENU position and velocity (`Vec3`) into a PX4 NED `TrajectorySetpoint`.
    pub fn to_trajectory_setpoint(
        &self,
        timestamp_us: u64,
        pos_enu: Vec3,
        vel_enu: Vec3,
        yaw_rad: f32,
    ) -> TrajectorySetpoint {
        TrajectorySetpoint {
            timestamp_us,
            position_ned: [pos_enu.y as f32, pos_enu.x as f32, -pos_enu.z as f32],
            velocity_ned: [vel_enu.y as f32, vel_enu.x as f32, -vel_enu.z as f32],
            yaw_rad,
        }
    }

    /// Builds an `OffboardControlMode` heartbeat for position+velocity control.
    pub fn offboard_heartbeat(&self, timestamp_us: u64) -> OffboardControlMode {
        OffboardControlMode {
            timestamp_us,
            position: true,
            velocity: true,
            acceleration: false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_enu_to_ned_trajectory_setpoint() {
        let adapter = UxrceAdapter::new(1);
        let sp = adapter.to_trajectory_setpoint(
            1_000,
            Vec3::new(10.0, 20.0, 5.0),
            Vec3::new(1.0, -2.0, 0.5),
            0.25,
        );
        assert_eq!(sp.timestamp_us, 1_000);
        assert_eq!(sp.position_ned, [20.0, 10.0, -5.0]);
        assert_eq!(sp.velocity_ned, [-2.0, 1.0, -0.5]);
        assert!((sp.yaw_rad - 0.25).abs() < 1e-6);
    }

    #[test]
    fn test_offboard_ready_checks_all_flags() {
        let mut status = VehicleStatus {
            timestamp_us: 42,
            arming_state: ArmingState::Armed,
            nav_state: NavState::Offboard,
            failsafe: false,
            pre_flight_checks_pass: true,
        };
        assert!(UxrceAdapter::is_offboard_ready(&status));
        status.failsafe = true;
        assert!(!UxrceAdapter::is_offboard_ready(&status));
    }

    #[test]
    fn test_offboard_heartbeat_flags() {
        let hb = UxrceAdapter::new(2).offboard_heartbeat(99);
        assert_eq!(hb.timestamp_us, 99);
        assert!(hb.position && hb.velocity && !hb.acceleration);
    }
}
