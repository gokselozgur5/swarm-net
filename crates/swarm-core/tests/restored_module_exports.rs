use std::mem::size_of;
use std::process::Command;

use swarm_core::{
    hover_thrust_estimator::HoverThrustEstimator, imu_vibration_monitor::VibrationMonitor,
    lidar_voxel_filter::Point3D, slope_hazard_detector::GroundSample,
    utm_corridor_booking::CorridorSlot, uwb_twr_clock_drift::DsTwrDelays,
    varint_zigzag_codec::MAX_VARINT64_BYTES,
};

const FILTERS: &str = "hover_thrust_estimator:: imu_vibration_monitor:: \
lidar_voxel_filter:: slope_hazard_detector:: utm_corridor_booking:: \
uwb_twr_clock_drift:: varint_zigzag_codec::";

#[test]
fn seven_public_modules_are_discovered() {
    let _keep = size_of::<HoverThrustEstimator>()
        + size_of::<VibrationMonitor>()
        + size_of::<Point3D>()
        + size_of::<GroundSample>()
        + size_of::<CorridorSlot>()
        + size_of::<DsTwrDelays>()
        + MAX_VARINT64_BYTES;
    let deps = std::env::current_exe().unwrap();
    let harness = std::fs::read_dir(deps.parent().unwrap())
        .unwrap()
        .filter_map(|entry| entry.ok())
        .map(|entry| entry.path())
        .filter(|path| {
            path.file_name().is_some_and(|name| {
                name.to_str().unwrap_or("").starts_with("swarm_core-") && path.extension().is_none()
            })
        })
        .max_by_key(|path| path.metadata().and_then(|meta| meta.modified()).ok())
        .expect("lib test harness");
    let mut args: Vec<_> = FILTERS.split_whitespace().collect();
    args.push("--list");
    let listed = Command::new(&harness).args(&args).output().unwrap();
    let text = String::from_utf8_lossy(&listed.stdout);
    let matched = text.lines().filter(|line| line.ends_with(": test")).count();
    assert!(
        listed.status.success() && matched == 19,
        "filter exit {:?} matched {matched}, want 19\n{text}{}",
        listed.status.code(),
        String::from_utf8_lossy(&listed.stderr)
    );
}
