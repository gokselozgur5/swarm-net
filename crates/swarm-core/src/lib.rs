//! High-performance core primitives for swarm-net.
//!
//! Archive entry points:
//!
//! - [`audit`]: [`AuditLog`] records what the operator did.
//! - [`replay`]: [`ReplayLog`] keeps frames; [`ReplayPlayer`] walks them.
//! - [`checkpoint`]: [`CheckpointStore`] saves a [`Checkpoint`] and restores its bytes, or returns [`CheckpointError`].
//!
//! ```
//! use swarm_core::{CheckpointError, CheckpointStore};
//!
//! fn main() -> Result<(), CheckpointError> {
//!     let mut store = CheckpointStore::new(2)?;
//!     let payload = b"hold".to_vec();
//!     store.save("snap", 1_000, payload.clone())?;
//!     let restored = store.restore("snap")?;
//!     assert_eq!(restored, payload.as_slice());
//!     Ok(())
//! }
//! ```

pub mod aabb_3d_raycast;
pub mod accel_six_point_cal;
pub mod accel_tilt_angles;
pub mod acoustic;
pub mod acoustic_beacon;
pub mod acoustic_modem;
pub mod acoustic_ranging_3d;
pub mod adaptive_ekf_noise;
pub mod adler32_rolling_hash;
pub mod adsb;
pub mod adsb_cpa_tracker;
pub mod aero_drag;
pub mod airspace;
pub mod airspace_notam;
pub mod airspeed_cal;
pub mod airspeed_density_alt;
pub mod alpha_beta_gamma_flt;
pub mod alpha_beta_tracker;
pub mod angle_wrap_math;
pub mod antigravity_iterm_boost;
pub mod aoa_stall_limiter;
pub mod apriltag;
pub mod archimedean_sar_spiral;
pub mod auction;
pub mod audit;
pub mod avoidance;
pub mod backcalc_pid_awu;
pub mod baro;
pub mod baro_qfe_offset;
pub mod baro_qnh_calibrator;
pub mod baro_temp_lapse;
pub mod baro_vario_filter;
pub mod base32_crockford;
pub mod battery;
pub mod battery_failsafe_fsm;
pub mod battery_heater;
pub mod battery_peukert_model;
pub mod battery_soh_estimator;
pub mod battery_thermal;
pub mod bench_sim;
pub mod biquad_notch_filter;
pub mod bitfield_packer;
pub mod blackbox_ring_buffer;
pub mod boids_flocking_3d;
pub mod boustrophedon;
pub mod boustrophedon_survey;
pub mod butterworth_biquad;
pub mod buzzer_tone_queue;
pub mod ca_cfar_detector;
pub mod camera_ground_footprint;
pub mod carrot_chasing_path;
pub mod catmull_rom_spline;
pub mod cbf_3d;
pub mod cell_voltage_balancer;
pub mod charging_dispatch_opt;
pub mod checkpoint;
pub mod circuit_breaker_fsm;
pub mod clock_sync;
pub mod cmd_ack_tracker;
pub mod cobs_serial_codec;
pub mod cold_soak_preheat;
pub mod comms_blackout;
pub mod compass_soft_iron;
pub mod complementary_attitude;
pub mod consensus;
pub mod convex_hull_2d;
pub mod coop_ugv;
pub mod coordinated_turn_bank;
pub mod cordic_sin_cos;
pub mod corridor_crosstrack_err;
pub mod cot;
pub mod coulomb_counter_soc;
pub mod crash_impact_detector;
pub mod crc32c_castagnoli;
pub mod crc8_maxim_dallas;
pub mod crosswind_crab_angle;
pub mod crsf_link_stats;
pub mod cubic_bezier_path;
pub mod cusum_change_detector;
pub mod cylinder_geofence;
pub mod dead_reckoning_2d;
pub mod deadband_hysteresis;
pub mod deconflict_4d;
pub mod delta_time_codec;
pub mod dock;
pub mod dock_scheduler;
pub mod doppler_freq_shift;
pub mod double_exp_smooth;
pub mod dronecan_crc_frame;
pub mod dshot_frame_codec;
pub mod dterm_dynamic_boost;
pub mod dubins;
pub mod ecef_enu_transform;
pub mod edf_task_scheduler;
pub mod ekf;
pub mod energy_router;
pub mod esc_thermal_limiter;
pub mod euler_dcm_rotation;
pub mod ewma_variance_track;
pub mod failover;
pub mod fault_injector;
pub mod fec_packet_recovery;
pub mod ffi;
pub mod fir_window_filter;
pub mod firmware_semver_cmp;
pub mod fixed_lru_cache;
pub mod fixed_point_q15;
pub mod fletcher16_checksum;
pub mod flight_event_log;
pub mod flight_mode_guard;
pub mod flight_recorder;
pub mod formation;
pub mod formation_leader_elect;
pub mod formation_morph;
pub mod geo_corridor;
pub mod geodetic_frame;
pub mod geofence;
pub mod geofence_3d_poly;
pub mod geofence_repulsion;
pub mod geohash_bbox_codec;
pub mod geohash_spatial_index;
pub mod geoid_undulation_grid;
pub mod ghostmesh;
pub mod gimbal;
pub mod gimbal_horizon_lock;
pub mod gimbal_lead_pursuit;
pub mod gimbal_stabilizer;
pub mod glide_slope_cone;
pub mod glideslope;
pub mod gnss_cn0_jam_detector;
pub mod gnss_raim_fault;
pub mod gnss_week_rollover;
pub mod goertzel_tone_detector;
pub mod gossip;
pub mod gps_dop_evaluator;
pub mod gps_spoof_detector;
pub mod great_circle_nav;
pub mod greedy_task_matcher;
pub mod gyro_static_bias_cal;
pub mod hamming_74_ecc;
pub mod hampel_outlier_filter;
pub mod health;
pub mod heartbeat_timeout_fsm;
pub mod helix_climb_planner;
pub mod hex_grid_coverage;
pub mod hilbert_curve_2d;
pub mod hover_thrust_estimator;
pub mod hungarian;
pub mod hz_rate_monitor;
pub mod icing_guard;
pub mod icp;
pub mod imu_allan_variance;
pub mod imu_preint;
pub mod imu_temp_compensator;
pub mod imu_vibration_monitor;
pub mod intel_hex_parser;
pub mod iterm_relax_guard;
pub mod jammer_loc;
pub mod jamming;
pub mod jitter_backoff_timer;
pub mod l1_lateral_guidance;
pub mod lamport_vector_clock;
pub mod lead_lag_compensator;
pub mod leaky_bucket_queue;
pub mod lidar;
pub mod lidar_ground_plane;
pub mod lidar_ground_ransac;
pub mod lidar_voxel_filter;
pub mod linear_regression_2d;
pub mod link_budget;
pub mod lipo_cell_imbalance;
pub mod lipo_dcir_estimator;
pub mod lora_duty_cycle;
pub mod los_guidance;
pub mod los_guidance_law;
pub mod lrc_ascii_checksum;
pub mod luhn_mod10_check;
pub mod lww_register_crdt;
pub mod mag_cal;
pub mod mag_declination_grid;
pub mod mag_hard_iron_cal;
pub mod mag_inclination_guard;
pub mod magnetic_anomaly;
pub mod magnetic_declination;
pub mod mahony_ahrs_filter;
pub mod mavlink;
pub mod mavlink_crc_frame;
pub mod median_3_filter;
pub mod mesh_congestion;
pub mod mesh_crypto;
pub mod mesh_gossip_digest;
pub mod mesh_qos_queue;
pub mod mesh_ttl_flood_guard;
pub mod metrics;
pub mod min_snap_segment;
pub mod mission_abort_fsm;
pub mod mission_checksum;
pub mod mission_dag_scheduler;
pub mod mission_dsl;
pub mod mission_energy_budget;
pub mod mission_interval_tick;
pub mod monte_carlo;
pub mod morton_zorder_codec;
pub mod motor_thermal_derate;
pub mod motorola_srec_parser;
pub mod mpc;
pub mod msp_v2_frame_codec;
pub mod multi_target_jpda;
pub mod nmea_gga_parser;
pub mod ntp_clock_offset;
pub mod obb_2d_sat_collision;
pub mod obstacle_cylinder_avoid;
pub mod optical_beacon;
pub mod optical_flow;
pub mod optical_flow_odometry;
pub mod orca;
pub mod orchestrator;
pub mod ota;
pub mod packet_bloom_filter;
pub mod parabolic_landing;
pub mod parachute_deploy_logic;
pub mod param_hash_sync;
pub mod particle_resample_sys;
pub mod path_astar;
pub mod patrol_accept;
pub mod patrol_after;
pub mod patrol_aim_heading;
pub mod patrol_alight;
pub mod patrol_battery_gate;
pub mod patrol_bear;
pub mod patrol_berth;
pub mod patrol_capture;
pub mod patrol_carry;
pub mod patrol_cast;
pub mod patrol_catch;
pub mod patrol_claim;
pub mod patrol_closure;
pub mod patrol_commit;
pub mod patrol_creep;
pub mod patrol_dash;
pub mod patrol_decline;
pub mod patrol_depart;
pub mod patrol_dock;
pub mod patrol_draft;
pub mod patrol_escort;
pub mod patrol_extend;
pub mod patrol_ferry;
pub mod patrol_fetch;
pub mod patrol_file;
pub mod patrol_fire;
pub mod patrol_flare;
pub mod patrol_flash;
pub mod patrol_flat;
pub mod patrol_fleet_dispatcher;
pub mod patrol_flick;
pub mod patrol_fling;
pub mod patrol_flip;
pub mod patrol_flit;
pub mod patrol_flock;
pub mod patrol_flog;
pub mod patrol_flop;
pub mod patrol_flow;
pub mod patrol_flue;
pub mod patrol_fluff;
pub mod patrol_fluid;
pub mod patrol_flush;
pub mod patrol_flute;
pub mod patrol_flux;
pub mod patrol_fly;
pub mod patrol_flyer;
pub mod patrol_flying;
pub mod patrol_flyoff;
pub mod patrol_flyover;
pub mod patrol_flypast;
pub mod patrol_flyway;
pub mod patrol_flywheel;
pub mod patrol_flywire;
pub mod patrol_flywise;
pub mod patrol_flywolf;
pub mod patrol_flyworm;
pub mod patrol_flywort;
pub mod patrol_flywound;
pub mod patrol_flywoven;
pub mod patrol_flywrap;
pub mod patrol_flywright;
pub mod patrol_flywrite;
pub mod patrol_flywrong;
pub mod patrol_flywrought;
pub mod patrol_flywrung;
pub mod patrol_flywry;
pub mod patrol_flywrye;
pub mod patrol_flywryed;
pub mod patrol_flyx;
pub mod patrol_flyxed;
pub mod patrol_flyxer;
pub mod patrol_flyxes;
pub mod patrol_flyxest;
pub mod patrol_flyxested;
pub mod patrol_flyy;
pub mod patrol_flyyed;
pub mod patrol_flyz;
pub mod patrol_flyza;
pub mod patrol_flyzb;
pub mod patrol_flyzc;
pub mod patrol_flyzd;
pub mod patrol_flyze;
pub mod patrol_flyzf;
pub mod patrol_flyzg;
pub mod patrol_flyzh;
pub mod patrol_flyzi;
pub mod patrol_flyzj;
pub mod patrol_flyzk;
pub mod patrol_flyzl;
pub mod patrol_flyzm;
pub mod patrol_flyzn;
pub mod patrol_flyzo;
pub mod patrol_flyzp;
pub mod patrol_flyzq;
pub mod patrol_flyzr;
pub mod patrol_flyzs;
pub mod patrol_flyzt;
pub mod patrol_flyzu;
pub mod patrol_sector_scorer;
pub mod patrol_settle;
pub mod patrol_slip;
pub mod patrol_sortie;
pub mod patrol_steady;
pub mod patrol_steer;
pub mod patrol_stick;
pub mod patrol_stride;
pub mod patrol_surge;
pub mod patrol_sweep;
pub mod patrol_time_to_go;
pub mod patrol_track_step;
pub mod patrol_true;
pub mod patrol_turn;
pub mod patrol_watch;
pub mod patrol_yaw_step;
pub mod patrol_yield;
pub mod payload;
pub mod payload_cg_trim;
pub mod payload_drop_point;
pub mod payload_sling;
pub mod pid;
pub mod pitot_icing_failsafe;
pub mod pitot_static_calibrator;
pub mod pn_counter_crdt;
pub mod poly_fence;
pub mod prearm_safety_checker;
pub mod priority_msg_queue;
pub mod propeller_efficiency;
pub mod propeller_icing_drag;
pub mod propeller_thrust_eff;
pub mod pure_pursuit_curve;
pub mod range_bearing_ekf;
pub mod rc_channel_failsafe;
pub mod rc_expo_rates;
pub mod relay;
pub mod relay_chain_placement;
pub mod relay_pid_autotuner;
pub mod reliable_ack_window;
pub mod replay;
pub mod rf_link_handover;
pub mod rf_prop;
pub mod rls_param_estimator;
pub mod ros2_bridge;
pub mod rotor_fault;
pub mod rssi_kalman_smoother;
pub mod rth_energy_corridor;
pub mod rtk_gps;
pub mod rtl_climb_profile;
pub mod runway_takeoff_roll;
pub mod safe_landing_scorer;
pub mod sar_grid;
pub mod sar_probability_map;
pub mod sar_sweep;
pub mod sbus_rc_decoder;
pub mod scalar_kalman_filter;
pub mod schmitt_trigger_latch;
pub mod second_order_lpf;
pub mod servo_slew_limiter;
pub mod setpoint_feedforward;
pub mod sim;
pub mod slam_2d;
pub mod slope_hazard_detector;
pub mod solar_endurance_planner;
pub mod solar_mppt;
pub mod spectrum;
pub mod spectrum_radar;
pub mod stall_envelope_guard;
pub mod stanley_path_tracker;
pub mod star_tracker;
pub mod status_led_pattern;
pub mod streaming_histogram;
pub mod sun_heading;
pub mod swarm_auction_v2;
pub mod swarm_comm_mst;
pub mod swarm_consensus_raft;
pub mod swarm_kpi;
pub mod swarm_partition_merge;
pub mod swarm_quarantine;
pub mod swarm_watchdog;
pub mod tak_sender;
pub mod task_watchdog_bank;
pub mod tdma;
pub mod tdma_slot_drift;
pub mod telemetry;
pub mod telemetry_compress;
pub mod terrain;
pub mod terrain_following;
pub mod terrain_nav;
pub mod tether_winch;
pub mod thermal;
pub mod thermal_camera_hotspot;
pub mod thermal_drift_table;
pub mod thermal_runaway;
pub mod tilt_comp_compass;
pub mod touchdown_land_detector;
pub mod triplex_sensor_voter;
pub mod utm_corridor_booking;
pub mod uwb;
pub mod uwb_nlos_classifier;
pub mod uwb_twr_clock_drift;
pub mod uxrce;
pub mod varint_zigzag_codec;
pub mod vec3;
pub mod vision;
pub mod voltage_sag_predictor;
pub mod voronoi;
pub mod vtol_transition_blend;
pub mod wake_turbulence;
pub mod waypoint_radius_check;
pub mod waypoint_spline_smoother;
pub mod weighted_grid_dijkstra;
pub mod welford_online_stats;
pub mod wind;
pub mod wind_gust_rejector;
pub mod wind_triangle_solver;
pub mod zenoh_bus;

pub use acoustic_beacon::{
    compute_residual_confidence, expected_range_difference_m, localize_acoustic_beacon,
    speed_of_sound_from_temp_c, tdoa_range_difference_m, AcousticBeaconError, BeaconEstimate,
    BeaconSolverConfig, ReceiverObservation, SolverMode, DEFAULT_SPEED_OF_SOUND_MPS,
};
pub use acoustic_modem::{
    crc16_ccitt, doppler_shift_hz, guard_symbol_and_tones, AcousticModem, AcousticModemConfig,
    AcousticModemError, AcousticPacket, ModemLinkMetrics, DEFAULT_SYNC_WORD, MAX_PAYLOAD_LEN,
    PREAMBLE_BYTE,
};
pub use adsb::{
    decode_df17_frame, AdsbError, AdsbFrame, AdsbPayload, AdsbTracker, AircraftState, IcaoAddress,
};
pub use aero_drag::{
    drag_force_n, dynamic_pressure_pa, terminal_velocity_mps, AeroDragConfig, AeroDragError,
};
pub use airspace::{AirspaceCorridor, AirspaceError, AirspaceManager, AltitudeBand};
pub use airspace_notam::{
    NotamError, NotamNotice, NotamRegistry, NotamSeverity, RerouteAdvisory, TfrVolume, TimeWindow,
};
pub use airspeed_cal::{
    cas_to_tas_mps, correct_differential_pressure_pa, dp_to_cas_mps, dp_to_ias_mps,
    estimate_scale_and_offset, estimate_zero_offset_pa, tas_to_cas_mps, AirspeedCalError,
    AirspeedCalibrator, AirspeedEstimate, CalibrationFit, PitotCalibration,
    SEA_LEVEL_SPEED_OF_SOUND_MPS,
};
pub use alpha_beta_tracker::{AlphaBetaConfig, AlphaBetaError, AlphaBetaState, AlphaBetaTracker};
pub use apriltag::{
    estimate_tag_pose, AprilTagError, CameraIntrinsics, TagDetection, TagFamily, TagPose,
};
pub use auction::{assign_tasks, Bid, TaskAssignment};
pub use audit::{AuditEntry, AuditLog, AuditSeverity};
pub use avoidance::{
    pairwise_repulsion, pairwise_repulsion_with_ids, separation_vector, AvoidanceConfig,
};
pub use baro::{
    calibrate_qnh, pressure_to_altitude, BaroAltimeter, BaroConfig, BaroError, BaroReading,
    ISA_SEA_LEVEL_HPA,
};
pub use battery::{BatteryConfig, BatteryModel, BatteryState, BatteryStatus};
pub use battery_heater::{
    compute_low_temp_derating, evaluate_preflight_gate, summarize_cell_temps, BatteryHeaterConfig,
    BatteryHeaterController, BatteryHeaterError, BatteryPackSample, HeaterCommand, HeaterMode,
    PreflightGate, PreflightStatus,
};
pub use battery_thermal::{
    classify_alert, derating_factor, step_thermal, BatteryThermalConfig, ThermalAlert,
};
pub use bench_sim::{run_swarm_benchmark, BenchConfig, BenchReport};
pub use boustrophedon::{
    generate_boustrophedon_path, BoustroConfig, BoustroError, BoustroPath, Waypoint2D,
};
pub use cbf_3d::{barrier_value, filter_velocity, CbfConfig, CbfError};
pub use checkpoint::{fnv1a_64, Checkpoint, CheckpointError, CheckpointStore};
pub use clock_sync::{
    compute_exchange_sample, estimate_linear_drift, local_to_swarm_time, reject_outliers,
    swarm_to_local_time, ClockModel, ClockSample, ClockSyncConfig, ClockSyncError, ClockSyncFilter,
    TimestampExchange,
};
pub use comms_blackout::{
    classify_blackout_phase, compute_drift_radius, propagate_dead_reckoning,
    select_nearest_safe_rally, BlackoutConfig, BlackoutError, BlackoutPhase, BlackoutSnapshot,
    BlackoutTracker, RallyPoint, RallySelection,
};
pub use consensus::{ConsensusError, ConsensusRound, ConsensusState, Proposal, Vote};
pub use coop_ugv::{CoopConfig, CoopCoordinator, CoopError, CoopState};
pub use cot::{CotEvent, CotPoint};
pub use deconflict_4d::{
    deconflict_trajectories, detect_conflicts, Conflict4D, DeconflictConfig, DeconflictError,
    Trajectory4D, Waypoint4D,
};
pub use dock::{DockError, DockSlot, DockState, DockStation};
pub use dock_scheduler::{
    compare_dock_requests, estimate_turnaround_sec, DockPriority, DockRequest, DockScheduler,
    DockSchedulerConfig, DockSchedulerError, PadReservation, PadSlotState,
};
pub use dubins::{plan_dubins_path, DubinsError, DubinsPath, DubinsWord, Pose2D, SegmentType};
pub use ekf::{Ekf6D, EkfConfig};
pub use energy_router::{
    estimate_leg_energy_wh, evaluate_agent_energy, remaining_wh_margin, requires_rth,
    reroute_or_handoff, select_handoff_candidate, wind_adjusted_ground_speed, EnergyAgent,
    EnergyDecision, EnergyRouterConfig, EnergyRouterError,
};
pub use failover::{
    FailoverConfig, FailoverPrediction, HealthSample, PredictiveFailover, RiskLevel,
};
pub use fault_injector::{ChaosFaultInjector, FaultConfig, FaultDecision, FaultStats};
pub use ffi::{
    swarm_assign_tasks, swarm_orca_step, swarm_sim_free, swarm_sim_new, swarm_sim_step,
    FfiAgentState, FfiBid, FfiSimMetrics, FfiTaskAssignment, FfiVec3, SwarmSimHandle,
};
pub use flight_recorder::{
    BlackboxWindow, FlightRecorder, FlightRecorderError, FlightSample, FrameSeverity,
    RecordedFrame, RecorderConfig, RecorderState,
};
pub use formation::{generate_formation, FormationKind};
pub use formation_morph::{
    adapt_formation_slots, plan_formation_morph, step_morph_transition, CorridorConstraint,
    FormationMorphError, MorphAgent, MorphConfig, MorphPlan, RoleAssignment,
};
pub use geo_corridor::{
    point_to_segment_distance_3d, segment_to_segment_distance_3d, CorridorConflict,
    CorridorReservation, GeoCorridor, GeoCorridorError, GeoCorridorRegistry, ShiftConfig,
    ShiftSuggestion, TimeSlot,
};
pub use geodetic_frame::{
    ecef_to_enu, ecef_to_lla, ecef_to_lla_with_config, enu_to_ecef, enu_to_lla,
    enu_to_lla_with_config, lla_to_ecef, lla_to_enu, wrap_lon_deg, EcefPoint, EcefToLlaConfig,
    EnuPoint, GeodeticError, LlaPoint, LocalTangentFrame, WGS84_A, WGS84_B, WGS84_E2, WGS84_EP2,
    WGS84_F,
};
pub use geofence::{Geofence, GeofenceShape};
pub use geofence_3d_poly::{Geofence3DPolyError, Geofence3DPrism};
pub use ghostmesh::{BeaconAdapter, FrameError, FrameKind, PeerEntry, WireFrame};
pub use gimbal::{GimbalAngles, GimbalConfig, GimbalConfigError, GimbalController};
pub use gimbal_stabilizer::{
    boresight_world_vector, clamp_gimbal_angles, compensate_attitude, look_at_enu,
    pointing_error_rad, wrap_angle_rad, ClampedAngles, EulerAngles, GimbalCommand,
    GimbalStabilizer, GimbalStabilizerConfig, GimbalStabilizerError,
};
pub use glideslope::{
    compute_descent_rate_cmd, compute_glideslope_error, flare_vertical_profile,
    should_trigger_go_around, ApproachGeometry, ApproachPhase, GlideslopeCommand, GlideslopeConfig,
    GlideslopeController, GlideslopeError, GlideslopeErrorMetrics, GoAroundReason,
};
pub use gossip::{GossipEntry, GossipError, GossipNode};
pub use health::{HealthConfig, HealthMonitor, NodeHealth, NodeStatus};
pub use hungarian::{solve_hungarian, AssignmentResult, HungarianError};
pub use icing_guard::{
    classify_icing_risk, classify_pitot_status, compute_dew_point_spread_c,
    compute_pitot_residual_mps, compute_thrust_efficiency_drop, recommend_icing_action,
    IcingAction, IcingAssessment, IcingGuard, IcingGuardConfig, IcingGuardError, IcingRiskLevel,
    IcingSample, PitotStatus,
};
pub use icp::{
    find_correspondences, icp_align_2d, solve_rigid_2d, transform_point, IcpConfig, IcpError,
    IcpResult, Transform2D,
};
pub use imu_preint::{ImuBias, ImuPreintError, ImuPreintegrator};
pub use jamming::{deterministic_roll, is_packet_dropped, JamZone, JammingFilter};
pub use lidar::{is_path_clear, nearest_obstacle, simulate_lidar_scan, LidarConfig, LidarScan};
pub use lidar_ground_plane::{
    assess_landing_site, estimate_ground_plane, evaluate_landing_safety, evaluate_plane_inliers,
    fit_plane_from_three_points, GroundPlaneError, GroundPlaneEstimate, LandingAssessment,
    LandingRejection, LandingSafetyConfig, PlaneModel, RansacConfig,
};
pub use link_budget::{
    assess_link_budget, compute_eirp_dbm, compute_fresnel_radius_m, compute_fspl_db,
    compute_thermal_noise_dbm, evaluate_fresnel_clearance, los_clearance_m, max_fspl_range_m,
    FresnelAssessment, LinkBudgetConfig, LinkBudgetError, LinkBudgetReport, LinkStatus,
    ObstacleGeometry, BOLTZMANN_J_PER_K, DEFAULT_FRESNEL_CLEARANCE_RATIO, DEFAULT_TEMP_K,
    SPEED_OF_LIGHT_MPS,
};
pub use lora_duty_cycle::{
    estimate_airtime, AirtimeEstimate, CodingRate, DutyCycleConfig, DutyCycleError,
    DutyCycleRegulator, LoRaBandwidth, LoRaFrameParams, SpreadingFactor, TxPermit, TxRecord,
};
pub use los_guidance::{
    cross_track_error, l1_guidance_accel, pn_intercept_accel, LosConfig, LosError,
};
pub use mag_cal::{tilt_compensated_heading, MagCalConfig, MagCalibrator};
pub use magnetic_anomaly::{
    compute_inclination_rad, evaluate_residuals, AnomalyAssessment, AnomalyConfig,
    AnomalyResiduals, DetectorStatus, HeadingSource, MagSample, MagneticAnomalyDetector,
    MagneticAnomalyError, MagneticReference,
};
pub use magnetic_declination::{
    compute_ned_field, estimate_declination, estimate_declination_with_config,
    magnetic_to_true_deg, magnetic_to_true_rad, true_to_magnetic_deg, true_to_magnetic_rad,
    wrap_heading_deg, wrap_heading_rad, wrap_signed_rad, DeclinationConfig, DeclinationError,
    DeclinationEstimate, GeoMagneticQuery, MagneticDeclinationEstimator, MagneticFieldVector,
};
pub use mesh_congestion::{
    ClassStats, CongestionConfig, CongestionError, DropReason, DropStats, EnqueueOutcome,
    MeshCongestionQueue, MeshPacket, TrafficClass,
};
pub use mesh_crypto::{compute_tag, verify_tag, AuthTag, CryptoError, ReplayWindow};
pub use metrics::{LatencyStats, SwarmMetrics};
pub use mission_checksum::{
    canonical_step_bytes, hash_internal_nodes, hash_leaf_bytes, hash_mission_step, sha256_digest,
    verify_mission, verify_proof, verify_step, Digest256, HashSide, InclusionProof,
    MissionChecksumError, MissionMerkleTree, ProofStep,
};
pub use mission_dsl::{parse_mission, validate_mission, DslError, MissionStep};
pub use mpc::{MpcConfig, MpcController, MpcError, MpcSolution};
pub use optical_beacon::{
    bearing_to_unit_dir, compute_strobe_crc4, decode_strobe_pulses, dir_to_bearing,
    encode_strobe_pulses, localize_optical_beacon, BeaconPayload, BearingObservation, OpticalBand,
    OpticalBeaconError, StrobeConfig, StrobePulse, TriangulatedBeacon, TriangulationConfig,
};
pub use optical_flow::{
    average_flow, estimate_ego_velocity, estimate_flow_lucas_kanade, FlowConfig, FlowVector,
    OpticalFlowError,
};
pub use orca::{orca_step, AgentState};
pub use orchestrator::{
    DroneNode, MissionPhase, OrchestratorConfig, OrchestratorError, SwarmOrchestrator,
};
pub use ota::{OtaError, OtaManager, OtaManifest, OtaSession, OtaStage, OtaVersion};
pub use parabolic_landing::{
    compute_descent_profile, ellipse_boundary_point, is_footprint_safe, predict_footprint,
    predict_landing_center, DispersionEllipse, LandingError, LandingFootprint, ParachuteConfig,
    ReleaseState, SafeZone,
};
pub use path_astar::{plan_path, GridCell, GridMap};
pub use payload::{PayloadConfig, PayloadController, PayloadError, PayloadSpec, PayloadState};
pub use payload_sling::{
    compute_anti_sway_accel, estimate_sling_tension_n, evaluate_sling_envelope, step_pendulum,
    PayloadSlingConfig, PayloadSlingController, PayloadSlingError, SlingDampingCommand,
    SlingEnvelopeEvaluation, SlingEnvelopeStatus, SlingState,
};
pub use pid::{PidConfig, PidController, PidError};
pub use poly_fence::{FenceMode, Point2D, PolygonFence};
pub use propeller_efficiency::{
    cruise_shaft_power_w, density_ratio_sigma, estimate_performance, hover_shaft_power_w,
    isa_air_density_kg_m3, max_available_thrust_n, solve_service_ceiling,
    FlightPerformanceEstimate, PropellerConfig, PropellerError, ServiceCeilingReport,
};
pub use relay::{plan_relay_positions, select_best_relay, RelayConfig, RelayError, RelayNode};
pub use replay::{ReplayFrame, ReplayLog, ReplayPlayer};
pub use rf_prop::{
    evaluate_link_budget, free_space_path_loss_db, log_distance_path_loss_db, path_loss_db,
    RfLinkBudget, RfLinkConfig, RfModel,
};
pub use ros2_bridge::{
    build_namespaced_topic, validate_topic_name, Durability, HistoryPolicy, Reliability,
    Ros2Bridge, Ros2Error, Ros2Header, Ros2Message, Ros2Qos,
};
pub use rotor_fault::{
    build_mixer_matrix, compute_achieved_wrench, evaluate_rotor_fault, AirframeType,
    AllocationResult, FaultRecoveryMode, RotorConfig, RotorFaultError, RotorHealthMask,
    WrenchCommand,
};
pub use rtk_gps::{
    estimated_accuracy_m, validate_solution, RtkConfig, RtkError, RtkFixMode, RtkSolution,
};
pub use sar_grid::{SarGridConfig, SarGridError, SarGridPlanner, SarSector};
pub use sar_sweep::{
    adaptive_track_spacing_m, compute_coverage_factor, compute_cumulative_pod,
    compute_single_pass_pod, plan_sar_sweep, solve_wind_crab, SarSweepConfig, SarSweepError,
    SweepPattern, SweepPlan, SweepWaypoint,
};
pub use sim::{SimAgent, SimConfig, SimStepMetrics, SimTask, SwarmSimulator};
pub use solar_mppt::{
    compute_incidence_cos, estimate_solar_power_w, estimate_wing_solar_power, forecast_net_balance,
    panel_normal_enu, simulate_energy_horizon, sun_unit_enu, EnergyBalanceConfig,
    EnergyBalanceReport, EnergyBalanceStatus, EnergySlot, HorizonForecast, IrradianceSample,
    MpptAction, MpptCommand, MpptConfig, MpptSample, PerturbObserveTracker, SolarMpptError,
    SolarPanelConfig, SolarPowerEstimate, WingAttitude,
};
pub use spectrum::{SpectrumAllocator, SpectrumChannel, SpectrumError};
pub use spectrum_radar::{
    classify_interference, estimate_noise_floor_dbm, score_channel, score_channels,
    select_cleanest_channel, ChannelScore, InterferenceClass, InterferenceEvent, RadarConfig,
    SpectrumRadarError, SpectrumSweep, SpectrumWaterfall,
};
pub use star_tracker::{
    angular_separation_rad, estimate_triad_attitude, normalize_vec, solve_lost_in_space,
    solve_wahba_attitude, AttitudeEstimate, AttitudeMatrix, CatalogStar, CatalogTriangle,
    StarCatalog, StarMatch, StarObservation, StarTrackerConfig, StarTrackerError,
};
pub use sun_heading::{
    compute_sun_position, estimate_heading_from_body_vec, estimate_sun_heading,
    tilt_level_sun_vector, wrap_2pi, wrap_pi, GeoLocation, HeadingEstimate, SunCompassEstimator,
    SunHeadingConfig, SunHeadingError, SunObservation, SunPosition, UtcTimestamp,
};
pub use swarm_auction_v2::{
    build_agent_bids, compute_battery_penalty, distance_3d, evaluate_bundle, marginal_task_value,
    run_combinatorial_auction, solve_winner_determination, AuctionAgent, AuctionConfig,
    AuctionError, AuctionOutcome, AuctionTask, BundleBid, BundleEvaluation,
};
pub use swarm_consensus_raft::{
    evaluate_lease_guard, is_log_up_to_date, quorum_threshold, Heartbeat, HeartbeatAck,
    LeaseStatus, NodeSnapshot, RaftConfig, RaftError, RaftNode, RaftRole, VoteReply, VoteRequest,
};
pub use swarm_kpi::{
    classify_sla_tier, compute_sla_score, detect_sla_breaches, evaluate_kpi_sample,
    score_completion_rate, score_energy_efficiency, score_formation_error, score_packet_loss,
    summarize_kpi_archive, KpiConfig, KpiError, KpiReport, KpiSample, KpiWeights, SlaMetric,
    SlaTier, SwarmKpiAggregator,
};
pub use swarm_quarantine::{
    apply_idle_trust_decay, evaluate_quarantine_transition, score_observation_anomaly,
    update_trust_score, validate_observation, AnomalyReport, NodeObservation, NodeTrustSnapshot,
    NodeTrustState, QuarantineConfig, QuarantineError, SwarmQuarantineRegistry,
};
pub use swarm_watchdog::{
    EscalationEvent, FleetHealthSummary, RecoveryAction, SubsystemConfig, SubsystemHealth,
    SubsystemStatus, SwarmWatchdog, WatchdogConfig, WatchdogError,
};
pub use tak_sender::{TakSender, TakSenderError, TakTransport};
pub use tdma::{TdmaConfig, TdmaError, TdmaScheduler};
pub use telemetry::{FailoverEvent, FailoverReason, TelemetryRecorder, TelemetrySnapshot};
pub use telemetry_compress::{
    compress_samples, compression_stats, decode_varint, decompress_samples, encode_varint,
    zigzag_decode, zigzag_encode, CompressionStats, QuantizedSample, TelemetryCompressError,
    FRAME_MAGIC, FRAME_VERSION, RAW_SAMPLE_BYTES,
};
pub use terrain::{TerrainGrid, TerrainSample};
pub use terrain_following::{
    analyze_ridge_profile, compute_climb_rate_cmd, guard_min_agl, sample_lookahead_profile,
    ClearanceStatus, ProfileAnalysis, RadarSample, TerrainFollowingCommand, TerrainFollowingConfig,
    TerrainFollowingController, TerrainFollowingError,
};
pub use tether_winch::{
    estimate_catenary_sag_m, estimate_tension_n, evaluate_tether_envelope, EnvelopeStatus,
    TetherEvaluation, TetherWinchConfig, TetherWinchController, TetherWinchError,
};
pub use thermal::{ThermalConfig, ThermalError, ThermalLevel, ThermalMonitor};
pub use thermal_runaway::{
    action_for_stage, classify_runaway_stage, compute_cell_imbalance, compute_thermal_slope,
    CellImbalanceReport, GuardAction, RunawayAssessment, RunawayStage, ThermalRunawayConfig,
    ThermalRunawayError, ThermalRunawayGuard,
};
pub use uwb::{trilaterate_2d, UwbAnchor, UwbError, UwbMeasurement};
pub use uxrce::{
    ArmingState, NavState, OffboardControlMode, TrajectorySetpoint, UxrceAdapter, VehicleStatus,
};
pub use vec3::Vec3;
pub mod vio;
pub use vio::{ImuSample, VioConfig, VioEstimator, VioState, VisualFeature};
pub use vision::{
    batch_handoff, handoff_detection, select_nearest_drone, Detection, DroneCandidate, HandoffTask,
};
pub use wake_turbulence::{
    advise_wake_separation, classify_wake_severity, compute_wake_geometry,
    estimate_circulation_m2s, evaluate_swarm_wake_guard, induced_tangential_velocity_mps,
    SeparationAdvisory, WakeConfig, WakeError, WakeGeometry, WakeLeader, WakeSeverity,
};
pub use wind::WindField;
pub use wind_gust_rejector::{
    accel_enu_to_tilt_rad, GustRejectionOutput, WindGustError, WindGustRejector, WindMeasurement,
    WindRejectorConfig,
};
pub mod wind_shear;
pub use wind_shear::{GustEstimate, ShearConfig, WindSample, WindShearAlert};
pub use zenoh_bus::{
    build_topic_key, validate_keyexpr, CongestionControl, Priority, ZenohError, ZenohQos,
    ZenohTopicRouter,
};

pub mod patrol_glance;
pub use gps_spoof_detector::{
    is_valid_sample, GpsSample, GpsSpoofDetector, SpoofConfig, SpoofStatus,
};
pub mod patrol_flyzzo;
pub use fec_packet_recovery::{FecConfig, FecError};

pub mod patrol_flyzzl;
pub use acoustic_ranging_3d::{AnchorMeasurement3d, RangingConfig3d};
pub mod patrol_leg_tick;
pub use boids_flocking_3d::{BoidState3d, BoidsConfig3d};

pub mod wind_estimator_ekf;
pub use wind_estimator_ekf::{
    WindConfig, WindEstimatorEkf, WindSample as EkfWindSample, WindState,
};

pub mod patrol_order;
pub use formation_leader_elect::{
    elect_formation_leader, is_valid_candidate, score_candidate, ElectionResult, ElectionWeights,
    LeaderCandidate,
};
pub mod patrol_flyzzq;
pub use gnss_raim_fault::{RaimConfig, RaimResult, RaimStatus};
pub mod patrol_flyzy;
pub use crosswind_crab_angle::{compute_crab_angle, CrabAngleError, CrabAngleResult};
pub mod tcas_resolution_advisory;
pub use tcas_resolution_advisory::{TcasAdvisory, TcasConfig};
pub mod token_bucket_shaper;
pub mod token_ring_barrier;
pub use token_ring_barrier::{BarrierConfig, BarrierError, BarrierState, TokenRingBarrier};
pub mod patrol_run;
pub use ca_cfar_detector::{CfarConfig, CfarDetection, CfarError};
pub mod waypoint_loiter_orbit;
pub use waypoint_loiter_orbit::{
    compute_loiter_orbit, LoiterOrbitCommand, LoiterOrbitConfig, LoiterOrbitError, OrbitDirection,
};
pub mod rf_fresnel_clearance;
pub use rf_fresnel_clearance::{FresnelConfig, FresnelError, FresnelResult};
pub mod terrain_los_occlusion;
pub use terrain_los_occlusion::{
    check_terrain_los, Point3, TerrainLosConfig, TerrainLosError, TerrainLosResult,
};
pub mod patrol_follow;
pub use gps_dop_evaluator::{evaluate_dop, DopError, DopMetrics, SatGeometry};
pub mod patrol_handoff;
pub use cell_voltage_balancer::{
    evaluate_pack_balance, validate_voltages, BalanceReport, BalanceStatus, BalancerConfig,
    BalancerError,
};
pub mod patrol_look;
pub use baro_vario_filter::{BaroVarioConfig, BaroVarioError, BaroVarioFilter, BaroVarioState};
pub mod swarm_task_rebalance;
pub use swarm_task_rebalance::{
    swarm_task_rebalance, validate_rebalance_inputs, RebalanceError, RebalanceNode, RebalanceTask,
    TaskMigration,
};
pub mod patrol_flyzzx;
pub use mag_declination_grid::{MagDeclinationError, MagDeclinationGrid};
pub mod sonar_agl_median;
pub use sonar_agl_median::{SonarAglConfig, SonarAglError, SonarAglFilter, SonarAglOutput};
pub mod patrol_flyzzh;
pub use parachute_deploy_logic::{
    step_parachute_deploy, validate_config, validate_telemetry, ChuteDeployConfig,
    ChuteDeployError, ChuteDeployState,
};
pub mod patrol_flyzzr;
pub use gnss_week_rollover::{
    gps_to_utc_unix_sec, resolve_gps_week, validate_gnss_inputs, GnssRolloverConfig,
    GnssRolloverError, GPS_EPOCH_UNIX_SEC, GPS_WEEK_MODULO, SECONDS_PER_WEEK,
};
pub mod patrol_grip;
pub use mavlink_crc_frame::{
    crc16_mcrf4xx, encode_mavlink_frame, validate_payload, verify_mavlink_frame, MavlinkCrcError,
    MavlinkFrameHeader, MavlinkSeqTracker,
};
pub mod patrol_flyzz;
pub use geoid_undulation_grid::{GeoidGridError, GeoidUndulationGrid};
pub mod patrol_flyzza;
pub use camera_ground_footprint::{
    compute_footprint, validate_camera_spec, validate_survey_params, CameraFootprintError,
    CameraSpec, FootprintResult, SurveyParams,
};
pub mod quad_motor_mixer;
pub use quad_motor_mixer::{
    mix_quad_motors, validate_command, MixerCommand, MixerConfig, MixerError,
};
pub mod patrol_go;
pub mod patrol_press;
pub mod patrol_flyzzn;
pub mod patrol_recall;
pub mod patrol_flyzzk;
pub mod patrol_flyzzz;
pub mod polygon_geofence_check;
pub mod quorum_vote_latch;
pub mod rf_link_budget_fspl;
pub mod vtx_channel_deconflict;
pub mod wind_gust_detector;
pub use wind_gust_detector::{
    WindGustConfig, WindGustDetector, WindGustError as WindGustDetectorError, WindGustStatus,
};
pub mod patrol_nest;
pub use doppler_freq_shift::{compute_doppler_shift, DopplerError, DopplerResult};
pub mod patrol_relay;
pub use imu_temp_compensator::{
    compensate_imu, ImuSample as ImuTempSample, ImuTempConfig, ImuTempError,
};
pub mod rotor_rpm_governor;
pub use rotor_rpm_governor::{GovernorConfig, GovernorError, RotorRpmGovernor};
pub mod solar_irradiance_model;
pub use solar_irradiance_model::{estimate_solar_harvest, SolarConfig, SolarError, SolarEstimate};
pub mod patrol_picture;
pub use dshot_frame_codec::{DShotError, DShotFrame};
pub mod rssi_logdist_trilat;
pub use rssi_logdist_trilat::{
    rssi_to_range_m, trilaterate_2d_rssi, validate_anchors, RssiAnchor2D, RssiLogDistConfig,
    RssiTrilatError,
};
pub mod patrol_flyzv;
pub mod patrol_flyzw;
pub use nmea_gga_parser::{parse_nmea_gga, GgaFix, NmeaError};
pub mod patrol_pace;
pub use dronecan_crc_frame::{
    crc16_ccitt_false, decode_transfer, encode_transfer, validate_frame_bytes,
    validate_transfer_id, DroneCanError, TailByte, MAX_TRANSFER_ID,
};
pub mod ubx_nav_pvt_parser;
pub use ubx_nav_pvt_parser::{
    encode_nav_pvt, fletcher8, parse_nav_pvt, validate_ubx_frame, UbxError, UbxNavPvt,
};
pub mod throttle_pid_attenuation;
pub use throttle_pid_attenuation::{
    apply_tpa, tpa_multiplier, validate_tpa_config, TpaConfig, TpaError, TpaScaledTerms,
};
pub mod patrol_onward;
pub mod tecs_energy_controller;
pub use antigravity_iterm_boost::{AntiGravityBooster, AntiGravityConfig, AntiGravityError};
pub mod patrol_push;
pub use crash_impact_detector::{CrashConfig, CrashError, CrashImpactDetector, CrashReason};
pub mod patrol_flyzzb;
pub use l1_lateral_guidance::{L1GuidanceCommand, L1GuidanceConfig, L1GuidanceError};
pub mod patrol_flyzzc;
pub use carrot_chasing_path::{
    compute_carrot_chasing, wrap_angle_pi, CarrotChasingConfig, CarrotChasingError,
    CarrotChasingOutput,
};
pub mod patrol_flyzzs;
pub use los_guidance_law::{IlosGuidance, LosGuidanceConfig, LosGuidanceError};
pub mod trapezoid_vel_profile;
pub use trapezoid_vel_profile::{
    TrapezoidConfig, TrapezoidError, TrapezoidProfile, TrapezoidState,
};
pub mod rdp_path_simplifier;
pub use rdp_path_simplifier::{simplify_rdp_3d, validate_rdp_inputs, RdpError, RdpWaypoint};
pub mod quat_slerp_interp;
pub use quat_slerp_interp::{
    normalize_quat, quat_geodesic_angle, quat_slerp, quat_slew_step, validate_t, Quat, SlerpError,
};
pub mod patrol_recover;
pub use ecef_enu_transform::{
    ecef_to_geodetic, geodetic_to_ecef, validate_geodetic, CoordError, EcefCoord, EnuCoord,
    GeodeticCoord,
};
pub mod patrol_flyzx;
pub use obb_2d_sat_collision::{Obb2D, ObbSatError, SatCollisionResult};
pub mod utm_zone_projector;
pub use utm_zone_projector::{
    compute_utm_zone, project_to_utm, validate_lat_lon, UtmProjection, UtmZoneError,
};
pub mod patrol_flyzzf;
pub use packet_bloom_filter::{BloomConfig, BloomError, PacketBloomFilter};
pub mod patrol_moor;
pub use circuit_breaker_fsm::{
    CircuitBreakerConfig, CircuitBreakerError, CircuitBreakerFsm, CircuitState,
};
pub mod patrol_flyzze;
pub use leaky_bucket_queue::{LeakyBucketConfig, LeakyBucketError, LeakyBucketQueue};
pub mod savitzky_golay_smooth;
pub use savitzky_golay_smooth::{
    savitzky_golay_smooth, validate_savgol_inputs, SavgolError, SavgolResult, SavgolWindow,
};
pub mod patrol_inch;
pub use hampel_outlier_filter::{HampelConfig, HampelError, HampelFilter, HampelOutput};
pub mod patrol_flyzzd;
pub use lead_lag_compensator::{LeadLagCompensator, LeadLagConfig, LeadLagError};
pub mod patrol_flyzzv;
pub use goertzel_tone_detector::{
    detect_goertzel_tone, validate_config as validate_goertzel_config,
    validate_samples as validate_goertzel_samples, GoertzelConfig, GoertzelError, GoertzelResult,
};
pub mod patrol_flyzzp;
pub use dead_reckoning_2d::{
    DeadReckoning2D, DeadReckoningConfig, DeadReckoningError, DeadReckoningState,
};
pub mod piecewise_linear_lut;
pub use piecewise_linear_lut::{BoundaryMode, LutError, PiecewiseLinearLut};
pub mod patrol_flyzzy;
pub use mag_hard_iron_cal::{
    apply_mag_calibration, calibrate_magnetometer, validate_samples as validate_mag_samples,
    MagCalConfig as HardIronMagCalConfig, MagCalError, MagCalResult,
};
pub mod patrol_flyzzi;
pub use complementary_attitude::{
    AttitudeState, ComplementaryAttitudeConfig, ComplementaryAttitudeError,
    ComplementaryAttitudeFilter,
};
pub mod patrol_flyzzg;
pub use ewma_variance_track::{EwmaConfig, EwmaError, EwmaReading, EwmaVarianceTracker};
pub mod patrol_flyzzm;
pub use linear_regression_2d::{
    fit_linear_regression, predict_y, validate_points as validate_regression_points,
    LinearRegressionError, LinearRegressionResult,
};
pub mod patrol_flyzzj;
pub use particle_resample_sys::{
    systematic_resample, validate_weights, ResampleError, ResampleResult,
};
pub mod rms_schedulability;
pub use rms_schedulability::{
    analyze_rms, validate_tasks as validate_rms_tasks, RmsError, RmsResult, RmsTask,
};
pub mod rle_telemetry_codec;
pub use rle_telemetry_codec::{decode_packbits, encode_packbits, RleError};
pub mod slip_frame_codec;
pub use slip_frame_codec::{
    decode_escape_byte, decode_slip, encode_slip, SlipConfig, SlipError, SLIP_END, SLIP_ESC,
    SLIP_ESC_END, SLIP_ESC_ESC,
};
pub mod patrol_haul;
pub use hamming_74_ecc::{
    decode_codeword, encode_nibble, validate_codeword, validate_nibble, HammingDecodeResult,
    HammingError, MAX_CODEWORD, MAX_NIBBLE,
};
pub mod patrol_glide;
pub use firmware_semver_cmp::{
    check_ota_upgrade, compare_semver, parse_component, parse_semver, SemVer, SemVerError,
    UpgradeCompatibility, UpgradePolicy,
};
pub mod patrol_quit;
pub use mission_interval_tick::{MissionIntervalTick, TickConfig, TickError, TickOutcome};
pub mod sliding_window_sum;
pub use sliding_window_sum::{SlidingWindowError, SlidingWindowSum, WindowSnapshot};
pub mod patrol_roost;
pub use battery_failsafe_fsm::{
    BatteryFailsafeConfig, BatteryFailsafeError, BatteryFailsafeFsm, BatteryStage,
};
pub mod telemetry_pool_alloc;
pub use telemetry_pool_alloc::{PoolError, PoolStats, TelemetryPoolAlloc};
pub mod patrol_flyzzu;
pub use luhn_mod10_check::{
    append_check_digit, compute_check_digit, validate_digits, verify_check_digit, AssetTagKind,
    LuhnError,
};
pub mod patrol_flyzzt;
pub use lrc_ascii_checksum::{
    append_lrc, compute_lrc, decode_hex_pair, encode_ascii_frame, verify_ascii_frame, verify_lrc,
    LrcError,
};
pub mod patrol_round_trip;
pub use intel_hex_parser::{
    compute_checksum, encode_record, parse_record, IntelHexError, IntelHexRecord, RecordType,
};
pub mod patrol_relief;
pub use motorola_srec_parser::{
    compute_srec_checksum, format_srec_line, parse_srec_line, SrecError, SrecRecord, SrecType,
};
pub mod radix2_fft_small;
pub use radix2_fft_small::{Complex, FftError, PeakFrequency};
pub mod patrol_flyzzw;
pub use fir_window_filter::{FirFilterConfig, FirFilterError, FirWindowFilter};

#[cfg(test)]
pub(crate) mod test_alloc;
