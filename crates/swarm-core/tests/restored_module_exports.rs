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
    let mut root = std::env::current_exe().unwrap();
    loop {
        assert!(root.pop(), "target root");
        let name = root.file_name().and_then(|n| n.to_str()).unwrap_or("");
        if name == "swarm-core" {
            break;
        }
        if name == "deps" {
            root.pop();
            root.push("build");
            root.push("swarm-core");
            break;
        }
    }
    let harness = lib_harness(&root).expect("lib test harness");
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

fn lib_harness(debug: &std::path::Path) -> Option<std::path::PathBuf> {
    let listed = Command::new("find")
        .arg(debug)
        .args(["-type", "f", "-name", "swarm_core-*"])
        .output()
        .ok()?;
    String::from_utf8_lossy(&listed.stdout)
        .lines()
        .map(std::path::PathBuf::from)
        .filter(|path| path.extension().is_none())
        .max_by_key(|path| path.metadata().and_then(|meta| meta.modified()).ok())
}
